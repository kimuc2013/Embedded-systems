/*
 * COSE421 Maze Runner
 * HW PWM + LiDAR(interrupt) + Accelerometer(I2C interrupt)
 *
 * ------------------------------------------------------------------
 * Peripheral / pin map  (Arduino Zero / SAMD21G18A)
 * ------------------------------------------------------------------
 * Motor:
 *   D8  = PA06 -> ENA -> TCC1/WO[0] hardware PWM
 *   D9  = PA07 -> IN1
 *   D10 = PA18 -> IN2
 *   D11 = PA16 -> IN3
 *   D12 = PA19 -> IN4
 *   D13 = PA17 -> ENB -> TCC2/WO[1] hardware PWM
 *
 * LiDAR (LD19):
 *   TX/Data -> RX(0) = PA11 = SERCOM2 RX, 230400 baud
 *
 * Accelerometer (LIS2DH12, I2C addr 0x18):
 *   SDA = PA22 = SERCOM3/PAD0
 *   SCL = PA23 = SERCOM3/PAD1, 100 kHz
 *
 * Bluetooth (HC-06, UART, 9600 baud) -- 속도 그래프 전송:
 *   TX = PA04 (A3) = SERCOM0/PAD0  -> HC-06 RXD
 *   RX = PA05 (A4) = SERCOM0/PAD1  <- HC-06 TXD
 *   (A4=PA05는 PAD1이라 TX 불가, RX 전용. HC-06 RXD는 반드시 A3에 연결)
 *
 * PC debug (Tera Term):
 *   SERCOM5 -> PB22/PB23, 115200 baud
 * ------------------------------------------------------------------
 */

#pragma GCC target ("thumb")

#include "sam.h"
#include <stdint.h>

/* ============================================================
 * LD19 constants
 * ============================================================ */

#define LD19_HEADER        0x54
#define LD19_VER_LEN       0x2C
#define LD19_PACKET_LEN    47
#define LD19_POINTS        12

/* 1 이면 CRC8 검증 후 깨진 패킷을 버린다. 0 이면 무조건 수용. */
#define LD19_CHECK_CRC     1

typedef struct {
    uint16_t distance;   // mm
    uint8_t intensity;
} LidarPoint;

typedef struct {
    uint16_t speed;
    uint16_t start_angle;    // 0.01 degree
    uint16_t end_angle;      // 0.01 degree
    uint16_t timestamp;
    LidarPoint point[LD19_POINTS];
} LidarFrame;

/* ============================================================
 * Motor pins
 * ============================================================ */

#define PIN_ENA        (1u << 6)    // PA06, D8, TCC1/WO[0]
#define PIN_IN1        (1u << 7)    // PA07, D9
#define PIN_IN2        (1u << 18)   // PA18, D10
#define PIN_IN3        (1u << 16)   // PA16, D11
#define PIN_IN4        (1u << 19)   // PA19, D12
#define PIN_ENB        (1u << 17)   // PA17, D13, TCC2/WO[1]

/* ============================================================
 * LiDAR angle settings
 * ============================================================ */

#define ANGLE_FRONT_CD       0
#define ANGLE_RIGHT_CD       9000
#define ANGLE_LEFT_CD        27000

/*
 * 앞을 막았는데 Front가 아니라 Right/Left가 줄면 이 값을 조정.
 */
#define ANGLE_OFFSET_CD      0

/*
 * 섹터 반각. ±12도.
 * 30cm 폭 미로에서는 좁게(±10~15도) 잡아야 전방 섹터가 양옆 벽을 안 물린다.
 * (예: 옆벽이 측면 13cm일 때 12도 지점은 13/sin12 ≈ 62cm라 전방으로 안 잡힘)
 * 넓은 곳 위주면 2000~3000(±20~30도)로 키워도 된다.
 */
#define SECTOR_HALF_WIDTH_CD 1200

/* ============================================================
 * Driving thresholds / speed / timing
 * ============================================================ */

#define INF_DISTANCE_CM          999

/*
 * 거리 임계값 (단위 cm). 미로 폭 ~30cm 기준으로 좁게 잡음.
 *
 * FRONT_BLOCK_CM : 전방이 이 거리 이내면 "막힘"으로 보고 회전.
 *                  너무 일찍 돌면 낮추고, 벽에 박으면(늦게 돌면) 올린다.
 * FRONT_SLOW_CM  : 이 거리 이내면 저속 전진(코너 직전 감속).
 * SIDE_OPEN_CM   : 옆이 이 거리보다 멀면 "뚫린 통로"로 판단(그쪽으로 회전).
 *                  30cm 복도의 옆벽은 보통 ~25cm 이내라 그보다 살짝 크게 잡는다.
 *                  옆 통로를 못 찾으면 낮추고, 벽을 통로로 착각하면 올린다.
 */
#define FRONT_BLOCK_CM          20
#define FRONT_SLOW_CM           30
#define SIDE_OPEN_CM            28

/* 하드웨어 PWM duty. */
#define DUTY_STOP               0
#define DUTY_LOW                75
#define DUTY_HIGH               90
#define DUTY_TURN               85

/*
 * 회전 시간(ms). 이제 drive_poll()이 1ms 단위로 종료를 판정하므로
 * 이 값이 실제 회전 시간으로 그대로 반영된다.
 * 회전이 부족하면 올리고, 너무 많이 돌면 내린다.
 */
#define TURN_RIGHT_MS           100
#define TURN_LEFT_MS            100
#define UTURN_MS                250

/*
 * 길 찾기 전략: 한쪽 벽 따라가기(wall follower).
 * 1 = 우수법(오른손, 오른쪽 우선), 0 = 좌수법(왼손, 왼쪽 우선).
 * 출구가 어느 쪽 벽으로 이어지는지에 따라 둘 중 하나가 출구로 간다.
 * (대각/특정 방향 출구면 1과 0을 둘 다 시도해서 맞는 쪽을 고른다)
 */
#define WALL_FOLLOW_RIGHT       1

#define DECISION_INTERVAL_MS    150
#define REPORT_INTERVAL_MS      500
#define ACCEL_INTERVAL_MS       200

/*
 * 8 MHz / (399 + 1) = 20 kHz PWM.
 */
#define PWM_PER_VALUE           399

/* ============================================================
 * I2C / LIS2DH12 accelerometer
 * ============================================================ */

#define LIS2DH12_ADDR        0x18    // 7-bit I2C address (SA0=0)
#define LIS2DH12_WHOAMI      0x0F
#define LIS2DH12_WHO_ID      0x33
#define LIS2DH12_CTRL_REG1   0x20
#define LIS2DH12_CTRL_REG4   0x23
#define LIS2DH12_OUT_X_L     0x28
#define LIS2DH12_AUTO_INC    0x80    // sub-address MSB=1 -> auto increment

/* CTRL_REG1 = ODR=0101(100Hz), LPen=0, Zen=Yen=Xen=1  -> 0x57 */
#define LIS2DH12_CTRL1_VAL   0x57
/* CTRL_REG4 = BDU=1, FS=00(+-2g), HR=0(10bit normal)   -> 0x80 */
#define LIS2DH12_CTRL4_VAL   0x80

/* SERCOM3 I2C baud: 강의 슬라이드 기준 d'32 = 0x20 (~100kHz SCL). */
#define I2C_BAUD_VAL         0x20

/*
 * 차량 진행축(가속도계 장착 방향에 맞게 0=X, 1=Y, 2=Z 선택).
 */
#define ACCEL_FORWARD_AXIS   0

#define ACCEL_CALIB_SAMPLES  10      // 200ms x 10 = 2s 동안 정지 상태로 영점
#define ACCEL_DEADBAND_MG    40      // 작은 흔들림 무시
/* +-2g normal(10-bit) 감도: 4 mg / digit, digit = (int16 >> 6). */
#define ACCEL_MG_PER_DIGIT   4

/* I2C 읽기 상태 머신 단계 */
enum {
    I2C_P_IDLE = 0,
    I2C_P_SUB,
    I2C_P_RESTART,
    I2C_P_READ
};

/* ============================================================
 * Bluetooth (HC-06) UART
 * ============================================================ */

/* 9600 baud @ 8MHz : 65536 x (1 - 16x9600/8e6) = 0xFB15 (강의자료 동일). */
#define BT_BAUD_REG          0xFB15

/* ============================================================
 * Global variables
 * ============================================================ */

volatile uint32_t g_ms_ticks = 0;

volatile uint8_t g_decision_flag = 0;
volatile uint8_t g_report_flag = 0;
volatile uint8_t g_accel_flag = 0;

volatile uint32_t g_last_decision_ms = 0;
volatile uint32_t g_last_report_ms = 0;
volatile uint32_t g_last_accel_ms = 0;

volatile uint16_t g_front_cm = INF_DISTANCE_CM;
volatile uint16_t g_right_cm = INF_DISTANCE_CM;
volatile uint16_t g_left_cm  = INF_DISTANCE_CM;

volatile uint32_t g_packet_count = 0;
volatile uint32_t g_total_packet_count = 0;
volatile uint32_t g_rx_byte_count = 0;
volatile uint32_t g_crc_error_count = 0;

const char *g_action_name = "STOP";

/* Accelerometer / I2C state */
volatile uint8_t g_accel_present = 0;
volatile uint8_t g_i2c_busy = 0;
volatile uint8_t g_accel_ready = 0;
volatile uint8_t g_i2c_phase = I2C_P_IDLE;
volatile uint8_t g_i2c_idx = 0;
volatile uint8_t g_accel_raw[6];

volatile uint8_t g_accel_calibrated = 0;
volatile uint8_t g_calib_n = 0;
volatile int32_t g_bias_accum = 0;
volatile int32_t g_bias_mg = 0;
volatile int32_t g_accel_mg = 0;       // forward axis accel (mg)
volatile int32_t g_speed_mm_s = 0;     // integrated speed (mm/s)
volatile int32_t g_speed_cm_s = 0;     // reported speed (cm/s)

/* ============================================================
 * Driving state
 * ============================================================ */

typedef enum {
    DRIVE_STOP = 0,
    DRIVE_FORWARD,
    DRIVE_TURN_RIGHT,
    DRIVE_TURN_LEFT,
    DRIVE_UTURN
} DriveState;

volatile DriveState g_drive_state = DRIVE_STOP;
volatile uint32_t g_state_start_ms = 0;
volatile uint32_t g_turn_dur_ms = 0;

/* 가속도계 영점 보정(정지 상태)이 끝나기 전엔 주행을 막는다. */
volatile uint8_t g_drive_enabled = 0;

/* ============================================================
 * Prototypes
 * ============================================================ */

void initializeSystemFor48MHz(void);
void GCLK_setup(void);
void PORT_setup(void);
void PWM_setup(void);
void USART_setup(void);
void I2C_setup(void);

void pwm_set_right(uint8_t duty);
void pwm_set_left(uint8_t duty);
void pwm_set_both(uint8_t duty);

void uart_putc(char c);
void uart_print(const char *s);
void uart_print_uint(uint32_t n);
void uart_print_distance(uint16_t d);
void bt_putc(char c);
void bt_print(const char *s);

static void fmt_int(char *buf, int32_t v);
static void fmt_hex8(char *buf, uint8_t v);

void print_state_name(DriveState state);
void print_status(void);

uint8_t lidar_parse_byte(uint8_t byte, LidarFrame *frame);
void update_lidar_distances(LidarFrame *frame);
uint16_t angle_distance_cd(uint16_t a, uint16_t b);
uint8_t angle_in_sector(uint16_t angle, uint16_t target);
void reset_lidar_window(void);

void set_drive_state(DriveState next);
uint8_t is_front_blocked(uint16_t front);
uint8_t is_right_open(uint16_t right);
uint8_t is_left_open(uint16_t left);
static void start_turn(DriveState st, uint32_t dur, const char *name);
void drive_poll(void);
void drive_decide(uint16_t front, uint16_t right,
                  uint16_t left, uint32_t packets);

void motor_stop(void);
void motor_forward(uint8_t duty);
void motor_turn_left(uint8_t duty);
void motor_turn_right(uint8_t duty);
void motor_uturn(uint8_t duty);

static int i2c_write_reg(uint8_t reg, uint8_t val);
static int i2c_read_reg(uint8_t reg, uint8_t *out);
void accel_init(void);
void i2c_enable_irq(void);
void accel_start_read(void);
void process_accel_and_report(void);
static void report_speed(int32_t v_cm_s, int32_t a_mg);

/* ============================================================
 * SysTick interrupt (1 ms @ 48 MHz CPU)
 * ============================================================ */

void SysTick_Handler(void)
{
    g_ms_ticks++;

    if ((g_ms_ticks - g_last_decision_ms) >= DECISION_INTERVAL_MS) {
        g_last_decision_ms = g_ms_ticks;
        g_decision_flag = 1;
    }

    if ((g_ms_ticks - g_last_report_ms) >= REPORT_INTERVAL_MS) {
        g_last_report_ms = g_ms_ticks;
        g_report_flag = 1;
    }

    if ((g_ms_ticks - g_last_accel_ms) >= ACCEL_INTERVAL_MS) {
        g_last_accel_ms = g_ms_ticks;
        g_accel_flag = 1;
    }
}

/* ============================================================
 * SERCOM2 interrupt: LD19 LiDAR RX
 * ============================================================ */

void SERCOM2_Handler(void)
{
    static LidarFrame frame;
    uint8_t rx_data;

    while (SERCOM2->USART.INTFLAG.bit.RXC == 1) {
        rx_data = (uint8_t)SERCOM2->USART.DATA.reg;
        g_rx_byte_count++;

        if (lidar_parse_byte(rx_data, &frame)) {
            update_lidar_distances(&frame);
            g_packet_count++;
            g_total_packet_count++;
        }
    }

    if (SERCOM2->USART.STATUS.reg != 0) {
        SERCOM2->USART.STATUS.reg =
            SERCOM_USART_STATUS_PERR |
            SERCOM_USART_STATUS_FERR |
            SERCOM_USART_STATUS_BUFOVF;
    }
}

/* ============================================================
 * SERCOM3 interrupt: LIS2DH12 I2C master read (interrupt-driven)
 *
 * 6 byte burst read (OUT_X_L .. OUT_Z_H), auto-increment sub-address.
 * "Use interrupt to read data from I2C" 요구사항을 만족한다.
 * ============================================================ */

void SERCOM3_Handler(void)
{
    /* Bus error / arbitration lost */
    if (SERCOM3->I2CM.INTFLAG.bit.ERROR) {
        SERCOM3->I2CM.CTRLB.bit.CMD = 0x3;      // STOP
        SERCOM3->I2CM.INTFLAG.reg =
            SERCOM_I2CM_INTFLAG_ERROR |
            SERCOM_I2CM_INTFLAG_MB |
            SERCOM_I2CM_INTFLAG_SB;
        g_i2c_busy = 0;
        g_i2c_phase = I2C_P_IDLE;
        return;
    }

    /* Master on Bus: address or write-data transmitted */
    if (SERCOM3->I2CM.INTFLAG.bit.MB) {
        if (SERCOM3->I2CM.STATUS.bit.RXNACK) {  // slave did not ACK
            SERCOM3->I2CM.CTRLB.bit.CMD = 0x3;  // STOP
            SERCOM3->I2CM.INTFLAG.reg = SERCOM_I2CM_INTFLAG_MB;
            g_i2c_busy = 0;
            g_i2c_phase = I2C_P_IDLE;
            return;
        }

        if (g_i2c_phase == I2C_P_SUB) {
            /* write address ACKed -> send sub-address (auto-increment) */
            SERCOM3->I2CM.DATA.reg = (LIS2DH12_OUT_X_L | LIS2DH12_AUTO_INC);
            g_i2c_phase = I2C_P_RESTART;
        }
        else if (g_i2c_phase == I2C_P_RESTART) {
            /* sub-address ACKed -> repeated START with read */
            SERCOM3->I2CM.CTRLB.bit.ACKACT = 0;
            SERCOM3->I2CM.ADDR.reg = (LIS2DH12_ADDR << 1) | 1;
            g_i2c_phase = I2C_P_READ;
            g_i2c_idx = 0;
        }
        else {
            SERCOM3->I2CM.CTRLB.bit.CMD = 0x3;  // unexpected -> STOP
            SERCOM3->I2CM.INTFLAG.reg = SERCOM_I2CM_INTFLAG_MB;
            g_i2c_busy = 0;
            g_i2c_phase = I2C_P_IDLE;
        }
        return;
    }

    /* Slave on Bus: a data byte has been received (smart mode) */
    if (SERCOM3->I2CM.INTFLAG.bit.SB) {
        if (g_i2c_idx >= 5) {
            /* last (6th) byte: NACK then STOP */
            SERCOM3->I2CM.CTRLB.bit.ACKACT = 1;
            g_accel_raw[g_i2c_idx++] = (uint8_t)SERCOM3->I2CM.DATA.reg;
            SERCOM3->I2CM.CTRLB.bit.CMD = 0x3;  // STOP
            g_i2c_phase = I2C_P_IDLE;
            g_i2c_busy = 0;
            g_accel_ready = 1;
        }
        else {
            /* ACK and continue: reading DATA auto-clocks next byte */
            SERCOM3->I2CM.CTRLB.bit.ACKACT = 0;
            g_accel_raw[g_i2c_idx++] = (uint8_t)SERCOM3->I2CM.DATA.reg;
        }
        return;
    }
}

/* ============================================================
 * main
 * ============================================================ */

int main(void)
{
    uint16_t front;
    uint16_t right;
    uint16_t left;
    uint32_t packets;

    SystemInit();

    initializeSystemFor48MHz();

    GCLK_setup();
    PORT_setup();
    PWM_setup();
    USART_setup();
    I2C_setup();

    SysTick_Config(48000);          // 48 MHz / 48000 = 1 kHz = 1 ms

    reset_lidar_window();
    motor_stop();

    uart_print("\r\n------------------------------\r\n");
    uart_print("Maze Runner: PWM + LiDAR + Accel + BT\r\n");
    uart_print("LiDAR : SERCOM2 RX interrupt\r\n");
    uart_print("Accel : SERCOM3 I2C interrupt (LIS2DH12)\r\n");
    uart_print("BT    : SERCOM0 UART 9600 (HC-06), speed stream\r\n");
    uart_print("Motor : TCC1/TCC2 hardware PWM\r\n");
    uart_print("------------------------------\r\n");

    bt_print("Maze Runner BT up\r\n");

    /* LIS2DH12 설정은 부팅 시 블로킹 I2C로 1회 수행(인터럽트 비활성 상태). */
    accel_init();
    /* 이후 200ms 주기 읽기는 인터럽트 구동. */
    i2c_enable_irq();

    /*
     * 시작 상태는 STOP. 가속도계가 있으면 영점 보정(약 2초, 정지 상태)이
     * 끝난 뒤 g_drive_enabled가 1이 되어 주행을 시작한다.
     * 가속도계가 없으면 accel_init()에서 바로 주행이 허용된다.
     */
    set_drive_state(DRIVE_STOP);
    g_turn_dur_ms = 0;

    __enable_irq();

    while (1) {
        /* 회전 종료를 1ms 단위로 판정 (결정 주기와 분리). */
        drive_poll();

        if (g_decision_flag) {
            g_decision_flag = 0;

            __disable_irq();
            front = g_front_cm;
            right = g_right_cm;
            left  = g_left_cm;
            packets = g_packet_count;
            reset_lidar_window();
            __enable_irq();

            drive_decide(front, right, left, packets);
        }

        if (g_accel_flag) {
            g_accel_flag = 0;
            accel_start_read();         // 인터럽트 구동 I2C 읽기 시작
        }

        if (g_accel_ready) {
            g_accel_ready = 0;
            process_accel_and_report(); // 속도 계산 + 블루투스 전송
        }

        if (g_report_flag) {
            g_report_flag = 0;
            print_status();
        }
    }

    return 0;
}

/* ============================================================
 * Clock setup
 * ============================================================ */

void GCLK_setup(void)
{
    /*
     * 주의: 예전 코드의 SYSCTRL->OSC8M.bit.PRESC = 0 줄을 제거했다.
     * OSC8M은 DFLL48M의 레퍼런스(GCLK gen3, /64)로 쓰이므로, OSC8M을
     * 8MHz로 올리면 48MHz DFLL이 폭주하여 CPU/SysTick 타이밍이 깨진다.
     *
     * 대신 GCLK gen2를 DFLL48M / 6 = 8MHz로 만들어 SERCOM/TCC에 공급한다.
     * (baud, PWM 계산이 모두 8MHz 가정이므로 그대로 유효)
     */
    SYSCTRL->OSC8M.bit.ONDEMAND = 0;

    /* APBC clocks */
    PM->APBCMASK.bit.SERCOM0_ = 1;   // Bluetooth (HC-06)
    PM->APBCMASK.bit.SERCOM2_ = 1;   // LiDAR (LD19)
    PM->APBCMASK.bit.SERCOM3_ = 1;   // I2C (LIS2DH12)
    PM->APBCMASK.bit.SERCOM5_ = 1;   // PC debug
    PM->APBCMASK.bit.TCC1_ = 1;
    PM->APBCMASK.bit.TCC2_ = 1;

    /* Generic Clock Generator 2 = DFLL48M / 6 = 8 MHz */
    GCLK->GENDIV.reg =
        GCLK_GENDIV_ID(2) |
        GCLK_GENDIV_DIV(6);
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->GENCTRL.reg =
        GCLK_GENCTRL_ID(2) |
        GCLK_GENCTRL_SRC_DFLL48M |
        GCLK_GENCTRL_GENEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    /* Route peripheral core clocks to GCLK gen 2 (8 MHz) */
    GCLK->CLKCTRL.reg =                              // SERCOM0 (BT)
        GCLK_CLKCTRL_ID(0x14) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->CLKCTRL.reg =                              // SERCOM2 (LiDAR)
        GCLK_CLKCTRL_ID(0x16) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->CLKCTRL.reg =                              // SERCOM3 (I2C)
        GCLK_CLKCTRL_ID(0x17) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->CLKCTRL.reg =                              // SERCOM5 (debug)
        GCLK_CLKCTRL_ID(0x19) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->CLKCTRL.reg =                              // TCC0/TCC1
        GCLK_CLKCTRL_ID(0x1A) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);

    GCLK->CLKCTRL.reg =                              // TCC2/TC3
        GCLK_CLKCTRL_ID(0x1B) | GCLK_CLKCTRL_GEN(2) | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY);
}

/* ============================================================
 * 48 MHz system clock setup (CPU = GCLK0 = DFLL48M)
 * OSC8M(1MHz, reset default) / 64 = 15.625kHz, x3072 = 48MHz
 * ============================================================ */

void initializeSystemFor48MHz(void)
{
    NVMCTRL->CTRLB.bit.RWS = NVMCTRL_CTRLB_RWS_HALF_Val;

    PM->APBAMASK.bit.GCLK_ = 1;

    GCLK->CTRL.bit.SWRST = 1;
    while (GCLK->CTRL.bit.SWRST && GCLK->STATUS.bit.SYNCBUSY) {}

    SYSCTRL->OSC8M.bit.ONDEMAND = 0;

    GCLK->GENDIV.reg =
        GCLK_GENDIV_ID(3) |
        GCLK_GENDIV_DIV(64);

    GCLK->GENCTRL.reg =
        GCLK_GENCTRL_ID(3) |
        GCLK_GENCTRL_SRC_OSC8M |
        GCLK_GENCTRL_GENEN;
    while (GCLK->STATUS.bit.SYNCBUSY) {}

    GCLK->CLKCTRL.reg =
        0x00 |
        GCLK_CLKCTRL_GEN(3) |
        GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY) {}

    SYSCTRL->DFLLCTRL.bit.ONDEMAND = 0;
    while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {}

    SYSCTRL->DFLLMUL.bit.MUL = 3072;
    SYSCTRL->DFLLMUL.bit.CSTEP = 1;
    SYSCTRL->DFLLMUL.bit.FSTEP = 1;
    while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {}

    SYSCTRL->DFLLCTRL.reg |=
        SYSCTRL_DFLLCTRL_MODE |
        SYSCTRL_DFLLCTRL_QLDIS;
    while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {}

    SYSCTRL->INTFLAG.bit.DFLLLCKC = 1;
    SYSCTRL->INTFLAG.bit.DFLLLCKF = 1;
    SYSCTRL->INTFLAG.bit.DFLLRDY = 1;

    SYSCTRL->DFLLCTRL.bit.ENABLE = 1;
    while (!SYSCTRL->PCLKSR.bit.DFLLRDY) {}

    while (!SYSCTRL->INTFLAG.bit.DFLLLCKC &&
           !SYSCTRL->INTFLAG.bit.DFLLLCKF) {}

    while (!SYSCTRL->INTFLAG.bit.DFLLRDY) {}

    GCLK->GENDIV.reg =
        GCLK_GENDIV_ID(0) |
        GCLK_GENDIV_DIV(0);
    while (GCLK->STATUS.bit.SYNCBUSY) {}

    GCLK->GENCTRL.reg =
        GCLK_GENCTRL_ID(0) |
        GCLK_GENCTRL_SRC_DFLL48M |
        GCLK_GENCTRL_IDC |
        GCLK_GENCTRL_GENEN;

    GCLK->GENCTRL.bit.OE = 1;

    while (GCLK->STATUS.bit.SYNCBUSY) {}
}

/* ============================================================
 * Port setup
 * ============================================================ */

void PORT_setup(void)
{
    /*
     * SERCOM5 UART (PC debug): PB22, PB23.
     */
    PORT->Group[1].PINCFG[22].reg = 0x41;
    PORT->Group[1].PINCFG[23].reg = 0x41;
    PORT->Group[1].PMUX[11].bit.PMUXE = 0x03;   // peripheral D
    PORT->Group[1].PMUX[11].bit.PMUXO = 0x03;

    /*
     * SERCOM2 UART (LiDAR): PA10, PA11. RX = PA11.
     */
    PORT->Group[0].PINCFG[10].reg = 0x41;
    PORT->Group[0].PINCFG[11].reg = 0x41;
    PORT->Group[0].PMUX[5].bit.PMUXE = 0x03;    // peripheral D
    PORT->Group[0].PMUX[5].bit.PMUXO = 0x03;

    /*
     * SERCOM0 UART (Bluetooth HC-06): PA04 = TX(PAD0), PA05 = RX(PAD1).
     */
    PORT->Group[0].PINCFG[4].reg = 0x41;
    PORT->Group[0].PINCFG[5].reg = 0x41;
    PORT->Group[0].PMUX[2].bit.PMUXE = 0x03;    // PA04 -> SERCOM0/PAD0 (D)
    PORT->Group[0].PMUX[2].bit.PMUXO = 0x03;    // PA05 -> SERCOM0/PAD1 (D)

    /*
     * SERCOM3 I2C (LIS2DH12): PA22 = SDA(PAD0), PA23 = SCL(PAD1).
     */
    PORT->Group[0].PINCFG[22].reg = PORT_PINCFG_PMUXEN;
    PORT->Group[0].PINCFG[23].reg = PORT_PINCFG_PMUXEN;
    PORT->Group[0].PMUX[11].bit.PMUXE = 0x02;   // PA22 -> SERCOM3/PAD0 (C)
    PORT->Group[0].PMUX[11].bit.PMUXO = 0x02;   // PA23 -> SERCOM3/PAD1 (C)

    /*
     * Motor direction pins as GPIO.
     */
    PORT->Group[0].PINCFG[7].reg  = 0x0;
    PORT->Group[0].PINCFG[16].reg = 0x0;
    PORT->Group[0].PINCFG[18].reg = 0x0;
    PORT->Group[0].PINCFG[19].reg = 0x0;

    PORT->Group[0].DIRSET.reg =
        PIN_IN1 | PIN_IN2 | PIN_IN3 | PIN_IN4;

    PORT->Group[0].OUTCLR.reg =
        PIN_IN1 | PIN_IN2 | PIN_IN3 | PIN_IN4;

    /*
     * ENA = PA06 = TCC1/WO[0], peripheral E.
     * ENB = PA17 = TCC2/WO[1], peripheral E.
     */
    PORT->Group[0].PINCFG[6].reg = PORT_PINCFG_PMUXEN;
    PORT->Group[0].PMUX[3].bit.PMUXE = 0x04;

    PORT->Group[0].PINCFG[17].reg = PORT_PINCFG_PMUXEN;
    PORT->Group[0].PMUX[8].bit.PMUXO = 0x04;
}

/* ============================================================
 * Hardware PWM setup
 * ============================================================ */

void PWM_setup(void)
{
    /* TCC1 -> PA06 / WO[0] / ENA */
    TCC1->CTRLA.bit.ENABLE = 0;
    while (TCC1->SYNCBUSY.bit.ENABLE);

    TCC1->CTRLA.bit.PRESCALER = 0;   // DIV1
    TCC1->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
    while (TCC1->SYNCBUSY.bit.WAVE);

    TCC1->PER.reg = PWM_PER_VALUE;
    while (TCC1->SYNCBUSY.bit.PER);

    TCC1->CC[0].reg = 0;
    while (TCC1->SYNCBUSY.bit.CC0);

    TCC1->CTRLA.bit.ENABLE = 1;
    while (TCC1->SYNCBUSY.bit.ENABLE);

    /* TCC2 -> PA17 / WO[1] / ENB */
    TCC2->CTRLA.bit.ENABLE = 0;
    while (TCC2->SYNCBUSY.bit.ENABLE);

    TCC2->CTRLA.bit.PRESCALER = 0;   // DIV1
    TCC2->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
    while (TCC2->SYNCBUSY.bit.WAVE);

    TCC2->PER.reg = PWM_PER_VALUE;
    while (TCC2->SYNCBUSY.bit.PER);

    TCC2->CC[1].reg = 0;
    while (TCC2->SYNCBUSY.bit.CC1);

    TCC2->CTRLA.bit.ENABLE = 1;
    while (TCC2->SYNCBUSY.bit.ENABLE);
}

void pwm_set_right(uint8_t duty)
{
    uint32_t cc;

    if (duty > 100) {
        duty = 100;
    }

    cc = ((uint32_t)PWM_PER_VALUE * duty) / 100;

    TCC1->CC[0].reg = cc;
    while (TCC1->SYNCBUSY.bit.CC0);
}

void pwm_set_left(uint8_t duty)
{
    uint32_t cc;

    if (duty > 100) {
        duty = 100;
    }

    cc = ((uint32_t)PWM_PER_VALUE * duty) / 100;

    TCC2->CC[1].reg = cc;
    while (TCC2->SYNCBUSY.bit.CC1);
}

void pwm_set_both(uint8_t duty)
{
    pwm_set_right(duty);
    pwm_set_left(duty);
}

/* ============================================================
 * USART setup (SERCOM5 debug, SERCOM2 LiDAR, SERCOM0 Bluetooth)
 * ============================================================ */

void USART_setup(void)
{
    /* SERCOM5: PC debug UART, 115200 baud. */
    SERCOM5->USART.CTRLA.bit.MODE = 1;
    SERCOM5->USART.CTRLA.bit.CMODE = 0;
    SERCOM5->USART.CTRLA.bit.RXPO = 3;
    SERCOM5->USART.CTRLA.bit.TXPO = 1;
    SERCOM5->USART.CTRLB.bit.CHSIZE = 0;
    SERCOM5->USART.CTRLA.bit.DORD = 1;
    SERCOM5->USART.BAUD.reg = 0xC504;
    SERCOM5->USART.CTRLB.bit.RXEN = 1;
    SERCOM5->USART.CTRLB.bit.TXEN = 1;
    SERCOM5->USART.CTRLA.bit.ENABLE = 1;

    /* SERCOM2: LD19 LiDAR UART, 230400 baud, RX interrupt. */
    SERCOM2->USART.CTRLA.bit.MODE = 1;
    SERCOM2->USART.CTRLA.bit.CMODE = 0;
    SERCOM2->USART.CTRLA.bit.RXPO = 3;
    SERCOM2->USART.CTRLA.bit.TXPO = 1;
    SERCOM2->USART.CTRLB.bit.CHSIZE = 0;
    SERCOM2->USART.CTRLA.bit.DORD = 1;
    SERCOM2->USART.BAUD.reg = 0x8A09;
    SERCOM2->USART.CTRLB.bit.RXEN = 1;
    SERCOM2->USART.CTRLB.bit.TXEN = 1;
    SERCOM2->USART.INTENSET.bit.RXC = 1;

    NVIC_ClearPendingIRQ(SERCOM2_IRQn);
    NVIC_SetPriority(SERCOM2_IRQn, 2);
    NVIC_EnableIRQ(SERCOM2_IRQn);

    SERCOM2->USART.CTRLA.bit.ENABLE = 1;

    /* SERCOM0: HC-06 Bluetooth UART, 9600 baud (TX로 속도 스트림 전송). */
    SERCOM0->USART.CTRLA.bit.MODE = 1;
    SERCOM0->USART.CTRLA.bit.CMODE = 0;
    SERCOM0->USART.CTRLA.bit.RXPO = 1;     // RX = PAD1 (PA05 / A4)
    SERCOM0->USART.CTRLA.bit.TXPO = 0;     // TX = PAD0 (PA04 / A3)
    SERCOM0->USART.CTRLB.bit.CHSIZE = 0;
    SERCOM0->USART.CTRLA.bit.DORD = 1;
    SERCOM0->USART.BAUD.reg = BT_BAUD_REG;
    SERCOM0->USART.CTRLB.bit.RXEN = 1;
    SERCOM0->USART.CTRLB.bit.TXEN = 1;
    SERCOM0->USART.CTRLA.bit.ENABLE = 1;
}

/* ============================================================
 * I2C setup (SERCOM3 host mode, no interrupt yet)
 * ============================================================ */

void I2C_setup(void)
{
    SERCOM3->I2CM.CTRLA.bit.SWRST = 1;
    while (SERCOM3->I2CM.SYNCBUSY.bit.SWRST ||
           SERCOM3->I2CM.CTRLA.bit.SWRST);

    SERCOM3->I2CM.CTRLA.bit.MODE = 0x5;     // I2C host
    SERCOM3->I2CM.CTRLB.bit.SMEN = 1;       // smart mode (auto ACK on DATA read)
    SERCOM3->I2CM.BAUD.bit.BAUD = I2C_BAUD_VAL;

    SERCOM3->I2CM.CTRLA.bit.ENABLE = 1;
    while (SERCOM3->I2CM.SYNCBUSY.bit.ENABLE);

    /* Force bus to IDLE */
    SERCOM3->I2CM.STATUS.bit.BUSSTATE = 1;
    while (SERCOM3->I2CM.SYNCBUSY.bit.SYSOP);
}

/* ============================================================
 * Blocking I2C helpers (used only during init, before SERCOM3 IRQ)
 * ============================================================ */

static int i2c_wait_mb(void)
{
    uint32_t t = 0;
    while (!SERCOM3->I2CM.INTFLAG.bit.MB) {
        if (SERCOM3->I2CM.INTFLAG.bit.ERROR) {
            return 0;
        }
        if (++t > 400000u) {
            return 0;   // timeout (no device / stuck bus)
        }
    }
    return 1;
}

static int i2c_wait_sb(void)
{
    uint32_t t = 0;
    while (!SERCOM3->I2CM.INTFLAG.bit.SB) {
        if (SERCOM3->I2CM.INTFLAG.bit.ERROR) {
            return 0;
        }
        if (++t > 400000u) {
            return 0;
        }
    }
    return 1;
}

static void i2c_stop(void)
{
    SERCOM3->I2CM.CTRLB.bit.CMD = 0x3;
    while (SERCOM3->I2CM.SYNCBUSY.bit.SYSOP);
}

static int i2c_write_reg(uint8_t reg, uint8_t val)
{
    SERCOM3->I2CM.ADDR.reg = (LIS2DH12_ADDR << 1) | 0;   // START + write
    if (!i2c_wait_mb()) return -1;
    if (SERCOM3->I2CM.STATUS.bit.RXNACK) { i2c_stop(); return -1; }

    SERCOM3->I2CM.DATA.reg = reg;
    if (!i2c_wait_mb()) return -1;
    if (SERCOM3->I2CM.STATUS.bit.RXNACK) { i2c_stop(); return -1; }

    SERCOM3->I2CM.DATA.reg = val;
    if (!i2c_wait_mb()) return -1;

    i2c_stop();
    return 0;
}

static int i2c_read_reg(uint8_t reg, uint8_t *out)
{
    SERCOM3->I2CM.ADDR.reg = (LIS2DH12_ADDR << 1) | 0;   // START + write
    if (!i2c_wait_mb()) return -1;
    if (SERCOM3->I2CM.STATUS.bit.RXNACK) { i2c_stop(); return -1; }

    SERCOM3->I2CM.DATA.reg = reg;                        // sub-address
    if (!i2c_wait_mb()) return -1;
    if (SERCOM3->I2CM.STATUS.bit.RXNACK) { i2c_stop(); return -1; }

    /* single byte read: NACK after the only byte */
    SERCOM3->I2CM.CTRLB.bit.ACKACT = 1;
    SERCOM3->I2CM.ADDR.reg = (LIS2DH12_ADDR << 1) | 1;   // repeated START + read
    if (!i2c_wait_sb()) return -1;

    *out = (uint8_t)SERCOM3->I2CM.DATA.reg;              // smart mode -> sends NACK
    i2c_stop();
    return 0;
}

/* ============================================================
 * UART print through SERCOM5 (debug)
 * ============================================================ */

void uart_putc(char c)
{
    while (SERCOM5->USART.INTFLAG.bit.DRE == 0);
    SERCOM5->USART.DATA.reg = c;
}

void uart_print(const char *s)
{
    while (*s) {
        uart_putc(*s++);
    }
}

void uart_print_uint(uint32_t n)
{
    char buf[12];
    int i;

    if (n == 0) {
        uart_putc('0');
        return;
    }

    i = 0;
    while (n > 0) {
        buf[i++] = '0' + (n % 10);
        n = n / 10;
    }
    while (i > 0) {
        uart_putc(buf[--i]);
    }
}

void uart_print_distance(uint16_t d)
{
    if (d == INF_DISTANCE_CM) {
        uart_print("OUT");
    }
    else {
        uart_print_uint(d);
    }
}

/* ============================================================
 * Bluetooth print through SERCOM0 (HC-06)
 * ============================================================ */

void bt_putc(char c)
{
    while (SERCOM0->USART.INTFLAG.bit.DRE == 0);
    SERCOM0->USART.DATA.reg = c;
}

void bt_print(const char *s)
{
    while (*s) {
        bt_putc(*s++);
    }
}

/* ============================================================
 * Small formatters
 * ============================================================ */

static void fmt_int(char *buf, int32_t v)
{
    char tmp[12];
    int i = 0;
    int j = 0;
    uint32_t n;

    if (v < 0) {
        buf[j++] = '-';
        n = (uint32_t)(-v);
    }
    else {
        n = (uint32_t)v;
    }

    if (n == 0) {
        tmp[i++] = '0';
    }
    while (n > 0) {
        tmp[i++] = '0' + (n % 10);
        n /= 10;
    }
    while (i > 0) {
        buf[j++] = tmp[--i];
    }
    buf[j] = 0;
}

static void fmt_hex8(char *buf, uint8_t v)
{
    const char *h = "0123456789ABCDEF";
    buf[0] = h[(v >> 4) & 0xF];
    buf[1] = h[v & 0xF];
    buf[2] = 0;
}

/* ============================================================
 * Status print (debug UART)
 * ============================================================ */

void print_state_name(DriveState state)
{
    if (state == DRIVE_FORWARD)         uart_print("FORWARD");
    else if (state == DRIVE_TURN_RIGHT) uart_print("TURN_RIGHT");
    else if (state == DRIVE_TURN_LEFT)  uart_print("TURN_LEFT");
    else if (state == DRIVE_UTURN)      uart_print("UTURN");
    else                                uart_print("STOP");
}

void print_status(void)
{
    char b[16];
    uint16_t front, right, left;
    uint32_t packets, total_packets, rx_bytes, crc_err;
    DriveState state;

    __disable_irq();
    front = g_front_cm;
    right = g_right_cm;
    left  = g_left_cm;
    packets = g_packet_count;
    total_packets = g_total_packet_count;
    rx_bytes = g_rx_byte_count;
    crc_err = g_crc_error_count;
    state = g_drive_state;
    __enable_irq();

    uart_print("Front:");  uart_print_distance(front);
    uart_print(" Right:"); uart_print_distance(right);
    uart_print(" Left:");  uart_print_distance(left);
    uart_print(" Act:");   uart_print(g_action_name);
    uart_print(" St:");    print_state_name(state);
    uart_print(" V:");     fmt_int(b, g_speed_cm_s); uart_print(b); uart_print("cm/s");
    uart_print(" A:");     fmt_int(b, g_accel_mg);   uart_print(b); uart_print("mg");
    uart_print(" Pkt:");   uart_print_uint(packets);
    uart_print(" Tot:");   uart_print_uint(total_packets);
    uart_print(" Crc:");   uart_print_uint(crc_err);
    uart_print(" RX:");    uart_print_uint(rx_bytes);
    uart_print("\r\n");
}

/* ============================================================
 * LD19 parser (with CRC8 verification)
 * ============================================================ */

/*
 * LDROBOT LD06/LD19/STL 시리즈 CRC8 (poly 0x4D, init 0, MSB-first).
 * 테이블 대신 비트 단위로 계산해 전사 오류를 피한다.
 */
static uint8_t ld19_crc8(const uint8_t *p, uint8_t len)
{
    uint8_t crc = 0;
    uint8_t i, b;

    for (i = 0; i < len; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x4D)
                               : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t lidar_parse_byte(uint8_t byte, LidarFrame *frame)
{
    static uint8_t raw[LD19_PACKET_LEN];
    static uint8_t idx = 0;
    int i;
    int base;

    if (idx == 0) {
        if (byte == LD19_HEADER) {
            raw[idx++] = byte;
        }
        return 0;
    }

    if (idx == 1) {
        if (byte == LD19_VER_LEN) {
            raw[idx++] = byte;
        }
        else {
            idx = 0;
        }
        return 0;
    }

    raw[idx++] = byte;

    if (idx < LD19_PACKET_LEN) {
        return 0;
    }

    idx = 0;

#if LD19_CHECK_CRC
    if (ld19_crc8(raw, LD19_PACKET_LEN - 1) != raw[LD19_PACKET_LEN - 1]) {
        g_crc_error_count++;
        return 0;   // drop corrupted frame
    }
#endif

    frame->speed       = ((uint16_t)raw[3] << 8) | raw[2];
    frame->start_angle = ((uint16_t)raw[5] << 8) | raw[4];

    for (i = 0; i < LD19_POINTS; i++) {
        base = 6 + i * 3;
        frame->point[i].distance =
            ((uint16_t)raw[base + 1] << 8) | raw[base];
        frame->point[i].intensity = raw[base + 2];
    }

    frame->end_angle = ((uint16_t)raw[43] << 8) | raw[42];
    frame->timestamp = ((uint16_t)raw[45] << 8) | raw[44];

    return 1;
}

/* ============================================================
 * LiDAR distance extraction
 * ============================================================ */

void update_lidar_distances(LidarFrame *frame)
{
    int i;
    int32_t start;
    int32_t end;
    int32_t delta;
    uint16_t angle;
    uint16_t distance_cm;

    start = frame->start_angle;
    end = frame->end_angle;

    delta = end - start;
    if (delta < 0) {
        delta += 36000;
    }

    for (i = 0; i < LD19_POINTS; i++) {
        uint16_t distance_mm = frame->point[i].distance;

        if (distance_mm == 0) {
            continue;
        }

        angle = (uint16_t)((start + (delta * i) / (LD19_POINTS - 1)) % 36000);
        angle = (uint16_t)((angle + ANGLE_OFFSET_CD) % 36000);

        distance_cm = distance_mm / 10;
        if (distance_cm == 0) {
            continue;
        }

        if (angle_in_sector(angle, ANGLE_FRONT_CD)) {
            if (distance_cm < g_front_cm) g_front_cm = distance_cm;
        }
        if (angle_in_sector(angle, ANGLE_RIGHT_CD)) {
            if (distance_cm < g_right_cm) g_right_cm = distance_cm;
        }
        if (angle_in_sector(angle, ANGLE_LEFT_CD)) {
            if (distance_cm < g_left_cm) g_left_cm = distance_cm;
        }
    }
}

uint16_t angle_distance_cd(uint16_t a, uint16_t b)
{
    uint16_t diff;

    if (a > b) diff = a - b;
    else       diff = b - a;

    if (diff > 18000) {
        diff = 36000 - diff;
    }
    return diff;
}

uint8_t angle_in_sector(uint16_t angle, uint16_t target)
{
    return angle_distance_cd(angle, target) <= SECTOR_HALF_WIDTH_CD;
}

void reset_lidar_window(void)
{
    g_front_cm = INF_DISTANCE_CM;
    g_right_cm = INF_DISTANCE_CM;
    g_left_cm  = INF_DISTANCE_CM;
    g_packet_count = 0;
}

/* ============================================================
 * Driving logic (FSM)
 *
 * drive_decide() : 150ms 결정 주기. FORWARD 상태에서만 새 회전/속도 결정.
 * drive_poll()   : 매 루프(=1ms급). 회전 상태의 종료 시각만 판정.
 * ============================================================ */

void set_drive_state(DriveState next)
{
    g_drive_state = next;
    g_state_start_ms = g_ms_ticks;
}

uint8_t is_front_blocked(uint16_t front)
{
    return (front != INF_DISTANCE_CM && front <= FRONT_BLOCK_CM);
}

uint8_t is_right_open(uint16_t right)
{
    return (right == INF_DISTANCE_CM || right > SIDE_OPEN_CM);
}

uint8_t is_left_open(uint16_t left)
{
    return (left == INF_DISTANCE_CM || left > SIDE_OPEN_CM);
}

static void start_turn(DriveState st, uint32_t dur, const char *name)
{
    set_drive_state(st);
    g_turn_dur_ms = dur;

    if (st == DRIVE_TURN_RIGHT)      motor_turn_right(DUTY_TURN);
    else if (st == DRIVE_TURN_LEFT)  motor_turn_left(DUTY_TURN);
    else                             motor_uturn(DUTY_TURN);

    g_action_name = name;
}

void drive_poll(void)
{
    uint32_t elapsed;

    if (g_drive_state == DRIVE_TURN_RIGHT ||
        g_drive_state == DRIVE_TURN_LEFT  ||
        g_drive_state == DRIVE_UTURN) {

        elapsed = g_ms_ticks - g_state_start_ms;

        if (elapsed >= g_turn_dur_ms) {
            set_drive_state(DRIVE_FORWARD);
            motor_forward(DUTY_HIGH);       // 다음 결정 주기에서 속도 재조정
            g_action_name = "TURN DONE";
        }
    }
}

void drive_decide(uint16_t front, uint16_t right,
                  uint16_t left, uint32_t packets)
{
    uint8_t front_clear;
    uint8_t right_open;
    uint8_t left_open;

    /* 가속도계 영점 보정 전에는 정지 유지. */
    if (!g_drive_enabled) {
        motor_stop();
        g_action_name = "CALIB";
        set_drive_state(DRIVE_STOP);
        return;
    }

    /* 회전 중이면 drive_poll()이 처리하므로 결정 로직은 건너뛴다. */
    if (g_drive_state == DRIVE_TURN_RIGHT ||
        g_drive_state == DRIVE_TURN_LEFT  ||
        g_drive_state == DRIVE_UTURN) {
        return;
    }

    if (packets == 0) {
        motor_stop();
        g_action_name = "NO LIDAR";
        set_drive_state(DRIVE_STOP);
        return;
    }

    if (g_drive_state == DRIVE_STOP) {
        set_drive_state(DRIVE_FORWARD);
    }

    front_clear = !is_front_blocked(front);
    right_open  = is_right_open(right);
    left_open   = is_left_open(left);

    /*
     * 한쪽 벽 따라가기. 우선순위 = 따라가는 쪽 > 직진 > 반대쪽 > U턴.
     * 핵심: 옆이 열리면 "앞이 뚫려 있어도" 그쪽으로 꺾는다.
     * 그래서 갈림길에서 옆길을 놓치지 않고, 막다른 길에선 같은 벽을 계속
     * 따라가므로 함정으로 직진하거나 시작점으로 되돌아오는 루프가 사라진다.
     */
#if WALL_FOLLOW_RIGHT
    if (right_open) {
        start_turn(DRIVE_TURN_RIGHT, TURN_RIGHT_MS, "WALL -> RIGHT");
        return;
    }
    if (!front_clear) {
        if (left_open) start_turn(DRIVE_TURN_LEFT, TURN_LEFT_MS, "WALL -> LEFT");
        else           start_turn(DRIVE_UTURN, UTURN_MS, "DEAD -> UTURN");
        return;
    }
#else
    if (left_open) {
        start_turn(DRIVE_TURN_LEFT, TURN_LEFT_MS, "WALL -> LEFT");
        return;
    }
    if (!front_clear) {
        if (right_open) start_turn(DRIVE_TURN_RIGHT, TURN_RIGHT_MS, "WALL -> RIGHT");
        else            start_turn(DRIVE_UTURN, UTURN_MS, "DEAD -> UTURN");
        return;
    }
#endif

    /* 위에서 안 꺾었으면 직진 (앞 여유에 따라 속도 조절). */
    if (front != INF_DISTANCE_CM && front <= FRONT_SLOW_CM) {
        motor_forward(DUTY_LOW);
        g_action_name = "FORWARD LOW";
    }
    else {
        motor_forward(DUTY_HIGH);
        g_action_name = "FORWARD HIGH";
    }

    set_drive_state(DRIVE_FORWARD);
}

/* ============================================================
 * Motor control
 * ============================================================ */

void motor_stop(void)
{
    pwm_set_both(0);
    PORT->Group[0].OUTCLR.reg =
        PIN_IN1 | PIN_IN2 | PIN_IN3 | PIN_IN4;
}

void motor_forward(uint8_t duty)
{
    PORT->Group[0].OUTSET.reg = PIN_IN1 | PIN_IN3;
    PORT->Group[0].OUTCLR.reg = PIN_IN2 | PIN_IN4;
    pwm_set_both(duty);
}

void motor_turn_right(uint8_t duty)
{
    PORT->Group[0].OUTCLR.reg = PIN_IN1;
    PORT->Group[0].OUTSET.reg = PIN_IN2;
    PORT->Group[0].OUTSET.reg = PIN_IN3;
    PORT->Group[0].OUTCLR.reg = PIN_IN4;
    pwm_set_both(duty);
}

void motor_turn_left(uint8_t duty)
{
    PORT->Group[0].OUTSET.reg = PIN_IN1;
    PORT->Group[0].OUTCLR.reg = PIN_IN2;
    PORT->Group[0].OUTCLR.reg = PIN_IN3;
    PORT->Group[0].OUTSET.reg = PIN_IN4;
    pwm_set_both(duty);
}

void motor_uturn(uint8_t duty)
{
    motor_turn_right(duty);
}

/* ============================================================
 * Accelerometer (LIS2DH12) : init, interrupt read, speed report
 * ============================================================ */

void accel_init(void)
{
    uint8_t who = 0;
    char b[4];

    g_accel_present = 0;

    if (i2c_read_reg(LIS2DH12_WHOAMI, &who) != 0) {
        uart_print("LIS2DH12: no ACK (check wiring / pull-ups)\r\n");
        g_drive_enabled = 1;        // 가속도계 없이도 주행은 진행
        return;
    }

    uart_print("LIS2DH12 WHO_AM_I=0x");
    fmt_hex8(b, who);
    uart_print(b);
    uart_print("\r\n");

    if (who != LIS2DH12_WHO_ID) {
        uart_print("LIS2DH12: unexpected WHO_AM_I, accel disabled\r\n");
        g_drive_enabled = 1;        // 가속도계 없이도 주행은 진행
        return;
    }

    i2c_write_reg(LIS2DH12_CTRL_REG1, LIS2DH12_CTRL1_VAL);   // 100Hz, XYZ
    i2c_write_reg(LIS2DH12_CTRL_REG4, LIS2DH12_CTRL4_VAL);   // BDU, +-2g

    g_accel_present = 1;
    uart_print("LIS2DH12 init OK (100Hz, +-2g). Keep car still: calibrating...\r\n");
}

void i2c_enable_irq(void)
{
    SERCOM3->I2CM.INTENSET.reg =
        SERCOM_I2CM_INTENSET_MB |
        SERCOM_I2CM_INTENSET_SB |
        SERCOM_I2CM_INTENSET_ERROR;

    NVIC_ClearPendingIRQ(SERCOM3_IRQn);
    NVIC_SetPriority(SERCOM3_IRQn, 2);
    NVIC_EnableIRQ(SERCOM3_IRQn);
}

/* 200ms 주기로 호출: 인터럽트 구동 6바이트 burst read 시작 */
void accel_start_read(void)
{
    if (!g_accel_present) {
        return;
    }
    if (g_i2c_busy) {
        return;     // 이전 변환이 아직 진행 중이면 이번 주기는 건너뜀
    }

    g_i2c_busy = 1;
    g_i2c_phase = I2C_P_SUB;
    g_i2c_idx = 0;

    SERCOM3->I2CM.CTRLB.bit.ACKACT = 0;
    SERCOM3->I2CM.ADDR.reg = (LIS2DH12_ADDR << 1) | 0;      // START + write
}

void process_accel_and_report(void)
{
    int16_t raw[3];
    int32_t mg[3];
    int32_t a;
    int32_t dv;

    raw[0] = (int16_t)(((uint16_t)g_accel_raw[1] << 8) | g_accel_raw[0]);
    raw[1] = (int16_t)(((uint16_t)g_accel_raw[3] << 8) | g_accel_raw[2]);
    raw[2] = (int16_t)(((uint16_t)g_accel_raw[5] << 8) | g_accel_raw[4]);

    /* normal mode 10-bit, left-justified -> >>6 ; +-2g -> 4 mg/digit */
    mg[0] = ((int32_t)(raw[0] >> 6)) * ACCEL_MG_PER_DIGIT;
    mg[1] = ((int32_t)(raw[1] >> 6)) * ACCEL_MG_PER_DIGIT;
    mg[2] = ((int32_t)(raw[2] >> 6)) * ACCEL_MG_PER_DIGIT;

    g_accel_mg = mg[ACCEL_FORWARD_AXIS];

    /* 부팅 직후 정지 상태에서 영점(중력/오프셋) 보정 */
    if (!g_accel_calibrated) {
        g_bias_accum += g_accel_mg;
        g_calib_n++;
        if (g_calib_n >= ACCEL_CALIB_SAMPLES) {
            g_bias_mg = g_bias_accum / ACCEL_CALIB_SAMPLES;
            g_accel_calibrated = 1;
            g_drive_enabled = 1;        // 영점 보정 끝 -> 주행 시작 허용
            uart_print("Calibration done. Driving enabled.\r\n");
        }
        g_speed_mm_s = 0;
        g_speed_cm_s = 0;

        report_speed(0, g_accel_mg);    // 보정 중에는 속도 0
        return;
    }

    a = g_accel_mg - g_bias_mg;             // 진행축 선형가속도 (mg)
    if (a > -ACCEL_DEADBAND_MG && a < ACCEL_DEADBAND_MG) {
        a = 0;
    }

    /*
     * 속도 적분: v += a*dt
     * 1 mg = 9.80665 mm/s^2, dt = 0.2 s  -> dv(mm/s) ~= a * 1961 / 1000
     * 가속도 적분만으로는 드리프트가 있으므로 매 스텝 *0.9 누설을 준다.
     * (정밀 측정이 아니라 속도 그래프용 추정값)
     */
    dv = (a * 1961) / 1000;
    g_speed_mm_s += dv;
    g_speed_mm_s = (g_speed_mm_s * 9) / 10;
    g_speed_cm_s = g_speed_mm_s / 10;

    /* HC-06 블루투스로 속도 스트림 전송 (PC에서 속도 그래프 플롯용) */
    report_speed(g_speed_cm_s, a);
}

/*
 * 200ms 속도 샘플을 "<속도cm/s>,<가속도mg>" CSV 한 줄로 HC-06(SERCOM0)에 전송.
 * PC쪽 시리얼 플로터/앱이 이 숫자를 받아 속도 그래프를 그린다.
 * (디버그용 현재 속도는 print_status의 V:/A: 필드에서도 500ms마다 볼 수 있다.)
 */
static void report_speed(int32_t v_cm_s, int32_t a_mg)
{
    char b[16];

    fmt_int(b, v_cm_s);
    bt_print(b);
    bt_putc(',');
    fmt_int(b, a_mg);
    bt_print(b);
    bt_print("\r\n");
}
