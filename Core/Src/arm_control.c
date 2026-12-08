#include "arm_control.h"
#include "drive_frame.h"
#include "main.h"

extern UART_HandleTypeDef huart2;

enum { BASE, SHOULDER, ELBOW, JOINT_COUNT };
enum { ARM_STEP_MS = 30, MOVE_MS = 80, SHOULDER_MOVE_MS = 68, CLAW_REPLY_GUARD_MS = 10,
       REPLY_TIMEOUT_MS = 35, DIRECT_TX_TIMEOUT_MS = 5, STARTUP_CENTER_STEP_MS = 1300,
       QUERY_SIZE = 9, REPLY_SIZE = 10, POSITION_PACKET_SIZE = 15 };

typedef struct
{
    uint8_t id;
    int minimum;
    int maximum;
    int polarity;
    int step;
} JointConfig;

enum { BASE_START_POSITION = 1203, BASE_HALF_TRAVEL = 703 };

static const JointConfig joint_config[JOINT_COUNT] = {
    [BASE]     = {4, BASE_START_POSITION - BASE_HALF_TRAVEL, BASE_START_POSITION + BASE_HALF_TRAVEL, 1, 14},
    [SHOULDER] = {3, 500, 2500, 1, 14},
    [ELBOW]    = {2, 980, 2020, 1, 4}
};

static int target[JOINT_COUNT];
static uint8_t known_positions;
static int pending_input[JOINT_COUNT], previous_input[JOINT_COUNT];
static int claw_last_direction;
static uint32_t claw_last_attempt_ms, claw_stop_reply_since;
static uint8_t claw_send_ok, claw_stop_reply_pending;
static uint8_t tx[POSITION_PACKET_SIZE], reply[REPLY_SIZE];
static unsigned tx_index, tx_length, reply_used, next_joint;
static unsigned query_joint = JOINT_COUNT;
static uint8_t receiving;
static uint32_t last_step_ms, reply_since;
static uint32_t startup_center_tick;
static unsigned startup_center_index;
static uint8_t startup_center_retry;

static void Decimal(uint8_t *out, unsigned digits, unsigned value)
{
    while (digits) {
        out[--digits] = (uint8_t)('0' + value % 10u);
        value /= 10u;
    }
}

static void ReleaseBus(void)
{
    /* PA2 uses its internal pull-up when the STM32 is not transmitting. */
    GPIOA->BSRR = GPIO_BSRR_BS2;
    MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF2 | GPIO_CRL_MODE2, GPIO_CRL_CNF2_1);
}

void Arm_Init(void)
{
    ReleaseBus();
    CLEAR_BIT(USART2->CR1, USART_CR1_TE | USART_CR1_RE);
    startup_center_tick = HAL_GetTick();
    startup_center_index = 0;
    startup_center_retry = 0;
}

static void StartPacket(unsigned joint, unsigned length)
{
    tx[0] = '#';
    Decimal(tx + 1, 3, joint_config[joint].id);
    tx_index = 0;
    tx_length = length;
    MODIFY_REG(USART2->CR1, USART_CR1_RE | USART_CR1_TE, USART_CR1_TE);
    /* Drive high and low only while transmitting, then release PA2 at TC. */
    MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF2 | GPIO_CRL_MODE2,
               GPIO_CRL_CNF2_1 | GPIO_CRL_MODE2_1);
}

static void RequestPosition(unsigned joint)
{
    query_joint = joint;
    StartPacket(joint, QUERY_SIZE);
    tx[4] = 'P';
    tx[5] = 'R';
    tx[6] = 'A';
    tx[7] = 'D';
    tx[8] = '!';
}

static void QueuePosition(unsigned joint, int position)
{
    StartPacket(joint, POSITION_PACKET_SIZE);
    tx[4] = 'P';
    Decimal(tx + 5, 4, (unsigned)position);
    tx[9] = 'T';
    unsigned move_ms = MOVE_MS;
    if (joint == SHOULDER) move_ms = SHOULDER_MOVE_MS;
    Decimal(tx + 10, 4, move_ms);
    tx[14] = '!';
}

/* Use the BusServoTest transmit mode, then release PA2 for other commands. */
static HAL_StatusTypeDef SendDirectCommand(const uint8_t *packet, uint16_t size)
{
    const uint32_t saved_cr1 = USART2->CR1;
    const uint32_t saved_cr3 = USART2->CR3;
    CLEAR_BIT(USART2->CR1, USART_CR1_UE);
    CLEAR_BIT(USART2->CR3, USART_CR3_HDSEL);
    USART2->CR1 = (saved_cr1 & ~USART_CR1_RE) | USART_CR1_TE;
    MODIFY_REG(GPIOA->CRL, GPIO_CRL_CNF2 | GPIO_CRL_MODE2,
               GPIO_CRL_CNF2_1 | GPIO_CRL_MODE2);

    HAL_StatusTypeDef result = HAL_UART_Transmit(&huart2, packet, size, DIRECT_TX_TIMEOUT_MS);
    ReleaseBus();
    CLEAR_BIT(USART2->CR1, USART_CR1_UE);
    USART2->CR3 = saved_cr3;
    USART2->CR1 = saved_cr1 & ~(USART_CR1_TE | USART_CR1_RE);
    return result;
}

static int StartupCenterBusy(uint32_t now)
{
    static const uint8_t centers[][POSITION_PACKET_SIZE + 1] = {
        "#004P1203T1200!", /* Base */
        "#003P1500T1200!", /* Shoulder */
        "#002P1500T1200!", /* Elbow */
        "#001P1159T1200!"  /* Claw */
    };
    const unsigned count = sizeof(centers) / sizeof(centers[0]);

    if (startup_center_index > count) return 0;
    if (now - startup_center_tick < STARTUP_CENTER_STEP_MS) return 1;
    if (startup_center_index == count) {
        ++startup_center_index;
        return 0;
    }

    startup_center_tick = now;
    if (!(GPIOA->IDR & GPIO_IDR_IDR2) ||
        SendDirectCommand(centers[startup_center_index], POSITION_PACKET_SIZE) != HAL_OK) {
        /* Retry once if the line is held low or transmission fails. */
        if (!startup_center_retry) {
            startup_center_retry = 1;
            return 1;
        }
    }
    startup_center_retry = 0;
    ++startup_center_index;
    return 1;
}

static HAL_StatusTypeDef SendClawCommand(int direction)
{
    /* Measured center: 1159; command endpoints: +/-659. */
    static const uint8_t positions[][POSITION_PACKET_SIZE + 1] = {
        "#001P0500T0550!",
        "#001P1818T0550!"
    };
    static const uint8_t stop[] = "#001PDST!";
    const uint8_t *packet = direction ? positions[direction > 0] : stop;
    const uint16_t size = direction ? POSITION_PACKET_SIZE : sizeof(stop) - 1;
    return SendDirectCommand(packet, size);
}

static void ReadPositionByte(uint8_t byte, int enabled)
{
    if (byte == '#') reply_used = 0;
    else if (reply_used == 0) return;

    reply[reply_used++] = byte;
    if (reply_used < REPLY_SIZE) return;
    reply_used = 0;
    if (reply[9] != '!' || reply[4] != 'P') return;

    for (unsigned i = 1; i <= 8; ++i) {
        if (i != 4 && (reply[i] < '0' || reply[i] > '9')) return;
    }
    unsigned id = 100u * (reply[1] - '0') + 10u * (reply[2] - '0') + (reply[3] - '0');
    if (id != joint_config[query_joint].id) return;

    int position = 0;
    for (unsigned i = 5; i <= 8; ++i) position = position * 10 + reply[i] - '0';
    if (position < 500 || position > 2500) return;

    if (enabled) {
        target[query_joint] = position;
        known_positions |= (uint8_t)(1u << query_joint);
    }
    query_joint = JOINT_COUNT;
    receiving = 0;
}

static int BusBusy(uint32_t now, int enabled)
{
    uint32_t status = USART2->SR;
    if (tx_index < tx_length) {
        if (status & USART_SR_TXE) USART2->DR = tx[tx_index++];
        return 1;
    }
    if (tx_length) {
        if (!(status & USART_SR_TC)) return 1;
        tx_length = 0;
        ReleaseBus();
        if (query_joint < JOINT_COUNT) {
            (void)USART2->DR;
            MODIFY_REG(USART2->CR1, USART_CR1_RE | USART_CR1_TE, USART_CR1_RE);
            receiving = 1;
            reply_since = now;
            reply_used = 0;
        } else {
            CLEAR_BIT(USART2->CR1, USART_CR1_TE | USART_CR1_RE);
        }
        return 1;
    }
    if (!receiving) return 0;

    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;
    if (status & (USART_SR_RXNE | errors)) {
        uint8_t byte = (uint8_t)USART2->DR;
        if (status & errors) reply_used = 0;
        else ReadPositionByte(byte, enabled);
    }
    if (receiving && now - reply_since >= REPLY_TIMEOUT_MS) {
        pending_input[query_joint] = 0;
        query_joint = JOINT_COUNT;
        receiving = 0;
    }
    return receiving;
}

static int Pair(uint8_t keys, uint8_t positive, uint8_t negative)
{
    return ((keys & positive) != 0) - ((keys & negative) != 0);
}

int Arm_Poll(uint32_t now, int enabled, int shoulder, uint8_t keys)
{
    if (StartupCenterBusy(now)) return enabled;
    const int busy = BusBusy(now, enabled);
    const int claw_direction = enabled ? Pair(keys, KEY_D, KEY_A) : 0;

    if (!enabled) {
        known_positions = 0;
        last_step_ms = now;
        for (unsigned joint = 0; joint < JOINT_COUNT; ++joint) {
            pending_input[joint] = previous_input[joint] = 0;
        }
    }

    if (claw_stop_reply_pending) {
        /* The servo can drive PA2 with #OK! after a stop. */
        if (now - claw_stop_reply_since < CLAW_REPLY_GUARD_MS) return enabled;
        claw_stop_reply_pending = 0;
    }

    if (!claw_direction && claw_last_direction) {
        if (!busy && (GPIOA->IDR & GPIO_IDR_IDR2)) {
            claw_send_ok = SendClawCommand(0) == HAL_OK;
            claw_stop_reply_since = now;
            claw_stop_reply_pending = 1;
            if (claw_send_ok) claw_last_direction = 0;
        }
        return enabled;
    }

    if (!enabled) return 0;

    const int inputs[JOINT_COUNT] = {
        [BASE] = Pair(keys, KEY_RIGHT, KEY_LEFT) * 100,
        [SHOULDER] = shoulder,
        [ELBOW] = Pair(keys, KEY_W, KEY_S) * 100,
    };
    const int repeat = now - last_step_ms >= ARM_STEP_MS;
    if (repeat) last_step_ms = now;

    int active = claw_direction != 0;
    for (unsigned joint = 0; joint < JOINT_COUNT; ++joint) {
        const int input = inputs[joint];
        const int previous = previous_input[joint];
        const int new_direction = !previous || (input > 0) != (previous > 0);
        if (input && (new_direction || repeat)) {
            pending_input[joint] = input;
        }
        previous_input[joint] = input;
        active |= input != 0 || pending_input[joint] != 0;
    }
    if (!active && !busy) known_positions = 0;
    if (busy) return 1;

    if (claw_direction &&
        (claw_direction != claw_last_direction ||
         (!claw_send_ok && now - claw_last_attempt_ms >= ARM_STEP_MS)) &&
        (GPIOA->IDR & GPIO_IDR_IDR2)) {
        claw_send_ok = SendClawCommand(claw_direction) == HAL_OK;
        claw_last_direction = claw_direction;
        claw_last_attempt_ms = now;
        return 1;
    }

    for (unsigned tries = 0; tries < JOINT_COUNT; ++tries) {
        const unsigned joint = next_joint;
        next_joint = (next_joint + 1) % JOINT_COUNT;
        const int input = pending_input[joint];
        if (!input) continue;
        if (!(GPIOA->IDR & GPIO_IDR_IDR2)) {
            /* Do not drive the line if it is already being held low. */
            pending_input[joint] = 0;
            continue;
        }

        const JointConfig *config = &joint_config[joint];
        if (!(known_positions & (1u << joint))) {
            RequestPosition(joint);
            return 1;
        }
        pending_input[joint] = 0;

        int step = input * config->step / 100;
        const int minimum_step = joint == SHOULDER ? 2 : 1;
        if (step > -minimum_step && step < minimum_step)
            step = input < 0 ? -minimum_step : minimum_step;
        const int current = target[joint];
        int position = current + config->polarity * step;

        /* Outside the calibrated range, allow small steps toward it only. */
        const int minimum = current < config->minimum ? current : config->minimum;
        const int maximum = current > config->maximum ? current : config->maximum;
        if (position < minimum) position = minimum;
        if (position > maximum) position = maximum;
        if (position == current) continue;
        target[joint] = position;
        QueuePosition(joint, position);
        return 1;
    }
    return active;
}
