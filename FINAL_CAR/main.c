#include "cyhal.h"
#include "cybsp.h"
#include "cy_pdl.h"
#include "cycfg_capsense.h"
#include "cycfg.h"
#include "cy_retarget_io.h"

// ----------------------------- Pin Definitions ------------------------------
#define TRIG_PIN1 (P9_4)
#define ECHO_PIN1 (P9_1)

#define TRIG_PIN2 (P9_7)
#define ECHO_PIN2 (P9_6)

#define MotorA1 (P5_5)
#define MotorA2 (P5_4)
#define MotorB1 (P5_7)
#define MotorB2 (P5_6)

#define ENCODER_A (P12_0)
#define ENCODER_B (P12_3)

#define I2C_FREQ (400000UL)
#define MPU6050_ADDR (0x68)
#define THRESHOLD_LIFT (500)
#define THRESHOLD_MOVE (2000)
#define OSCILLATION_THRESHOLD (1500)

#define SLIDER_LEFT_THRESHOLD 100
#define SLIDER_RIGHT_THRESHOLD 150
#define TICKS_PER_METER 245
#define TICKS_PER_90DEGREE 35
#define MAX_GESTURES 64
#define LED_PIN (P13_7)

#define CAPSENSE_INTR_PRIORITY 7U

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} SensorData;

cyhal_i2c_t mI2C;
cyhal_i2c_cfg_t mI2C_cfg;
SensorData accel, gyro;

cyhal_pwm_t pwm_objA1;
cyhal_pwm_t pwm_objA2;
cyhal_pwm_t pwm_objB1;
cyhal_pwm_t pwm_objB2;
bool stopMotors = false;

uint32_t count_EncoderA = 0;
uint32_t count_EncoderB = 0;

bool scanComplete = false;

typedef enum {
    MOVE_FORWARD,
    ROTATE_LEFT,
    ROTATE_RIGHT
} gesture_t;

gesture_t gestures[MAX_GESTURES];
uint32_t gesture_count = 0;
uint32_t current_gesture_index = 0;
bool btn1_pressed = false;

// ----------------------------- Function Prototypes ---------------------------
void ISR_EncoderA(void* handler_arg, cyhal_gpio_event_t event);
void ISR_EncoderB(void* handler_arg, cyhal_gpio_event_t event);
float read_ultrasonic_sensor(cyhal_gpio_t trig_pin, cyhal_gpio_t echo_pin);
void stop_motor(void);
void move_forward(int speed, uint32_t meters);
void rotate(int speed, bool turn_left, uint32_t degrees);
void mpu6050_init(cyhal_i2c_t* i2c);
void read_mpu6050_data(cyhal_i2c_t* i2c, SensorData* accel, SensorData* gyro);
void check_movements(SensorData accel, SensorData gyro);
cy_rslt_t initCapSense(void);
static void capsense_isr(void);
void endScanCallback(cy_stc_active_scan_sns_t * ptrActiveScan);
void processTouch(void);
void replayGestures(void);

// ----------------------------- Main Function -------------------------------
int main(void)
{
    cybsp_init();

    __enable_irq();
    cy_retarget_io_init(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX, CY_RETARGET_IO_BAUDRATE);

    cyhal_gpio_init(TRIG_PIN1, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    cyhal_gpio_init(ECHO_PIN1, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, false);
    cyhal_gpio_init(TRIG_PIN2, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    cyhal_gpio_init(ECHO_PIN2, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, false);

    cyhal_gpio_init(ENCODER_A, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, 0U);
    cyhal_gpio_register_callback(ENCODER_A, &(cyhal_gpio_callback_data_t){ .callback = ISR_EncoderA });
    cyhal_gpio_enable_event(ENCODER_A, CYHAL_GPIO_IRQ_RISE, 3, true);
    cyhal_gpio_init(ENCODER_B, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE, 0U);
    cyhal_gpio_register_callback(ENCODER_B, &(cyhal_gpio_callback_data_t){ .callback = ISR_EncoderB });
    cyhal_gpio_enable_event(ENCODER_B, CYHAL_GPIO_IRQ_RISE, 3, true);

    cyhal_pwm_init(&pwm_objA1, MotorA1, NULL);
    cyhal_pwm_init(&pwm_objA2, MotorA2, NULL);
    cyhal_pwm_init(&pwm_objB1, MotorB1, NULL);
    cyhal_pwm_init(&pwm_objB2, MotorB2, NULL);

    mI2C_cfg.is_slave = false;
    mI2C_cfg.address = 0;
    mI2C_cfg.frequencyhal_hz = I2C_FREQ;
    cyhal_i2c_init(&mI2C, CYBSP_I2C_SDA, CYBSP_I2C_SCL, NULL);
    cyhal_i2c_configure(&mI2C, &mI2C_cfg);

    mpu6050_init(&mI2C);

    initCapSense();
    Cy_CapSense_ScanAllWidgets(&cy_capsense_context);
    cyhal_gpio_init(LED_PIN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);

    for (;;)
    {
        if(scanComplete == true){
            Cy_CapSense_ProcessAllWidgets(&cy_capsense_context);
            processTouch();
            Cy_CapSense_ScanAllWidgets(&cy_capsense_context);
            scanComplete = false;
        }

        if (btn1_pressed == true)
        {
            read_mpu6050_data(&mI2C, &accel, &gyro);
            check_movements(accel, gyro);
            printf("Accel X: %d, Y: %d, Z: %d | Gyro X: %d, Y: %d, Z: %d\r\n", accel.x, accel.y, accel.z, gyro.x, gyro.y, gyro.z);

            float distance1 = read_ultrasonic_sensor(TRIG_PIN1, ECHO_PIN1);
            float distance2 = read_ultrasonic_sensor(TRIG_PIN2, ECHO_PIN2);

            if (distance1 > 50) { distance1 = 50; }
            if (distance2 > 50) { distance2 = 50; }

            printf("Sensor 1 - Distance: %.2f cm | Sensor 2 - Distance: %.2f cm\r\n", distance1, distance2);
            if (distance1 < 12 || distance2 < 12)
            {
                stop_motor();
                printf("Obstacle detected, executing avoidance...\r\n");

                if (distance1 < distance2)
                {
                    rotate(80, false, 90);
                }
                else
                {
                    rotate(80, true, 90);
                }
                move_forward(100, 1);
            }
            else
            {
            	replayGestures();
            	btn1_pressed = false;
            }
        }
        cyhal_system_delay_ms(100);
    }
}

// ----------------------------- MPU6050 Functions ---------------------------
void mpu6050_init(cyhal_i2c_t* i2c) {
    uint8_t data[2];
    data[0] = 0x6B; data[1] = 0x00;
    cyhal_i2c_master_write(i2c, MPU6050_ADDR, data, 2, 0, true);

    data[0] = 0x1C; data[1] = 0x10;
    cyhal_i2c_master_write(i2c, MPU6050_ADDR, data, 2, 0, true);

    data[0] = 0x1B; data[1] = 0x10;
    cyhal_i2c_master_write(i2c, MPU6050_ADDR, data, 2, 0, true);
}

void read_mpu6050_data(cyhal_i2c_t* i2c, SensorData* accel, SensorData* gyro) {
    uint8_t data[14];
    data[0] = 0x3B;
    cyhal_i2c_master_write(i2c, MPU6050_ADDR, data, 1, 0, true);
    cyhal_i2c_master_read(i2c, MPU6050_ADDR, data, sizeof(data), 0, true);

    accel->x = ((data[0] << 8) | data[1]);
    accel->y = ((data[2] << 8) | data[3]);
    accel->z = ((data[4] << 8) | data[5]);
    gyro->x = ((data[8] << 8) | data[9]);
    gyro->y = ((data[10] << 8) | data[11]);
    gyro->z = ((data[12] << 8) | data[13]);
    printf("MPU6050 Data - Accel X: %d, Y: %d, Z: %d | Gyro X: %d, Y: %d, Z: %d\r\n", accel->x, accel->y, accel->z, gyro->x, gyro->y, gyro->z);
}

void check_movements(SensorData accel, SensorData gyro) {
    if (accel.z < THRESHOLD_LIFT)
    {
        stop_motor();
        stopMotors = true;
        printf("Lift detected! Stopping motor\r\n");
    }
    else if (accel.x > THRESHOLD_MOVE || accel.y > THRESHOLD_MOVE)
    {
        stop_motor();
        stopMotors = true;
        printf("Movement detected! Stopping motor\r\n");
    }
    else if (gyro.x > OSCILLATION_THRESHOLD || gyro.y > OSCILLATION_THRESHOLD || gyro.z > OSCILLATION_THRESHOLD)
    {
        stop_motor();
        stopMotors = true;
        printf("Oscillation detected! Stopping motor\r\n");
    }
    else
    {
        stopMotors = false;
    }
}

// ----------------------------- Interrupt Handlers ----------------------------
void ISR_EncoderA(void* handler_arg, cyhal_gpio_event_t event)
{
    count_EncoderA++;
}

void ISR_EncoderB(void* handler_arg, cyhal_gpio_event_t event)
{
    count_EncoderB++;
}

// ----------------------------- Ultrasonic Sensor Function --------------------
float read_ultrasonic_sensor(cyhal_gpio_t trig_pin, cyhal_gpio_t echo_pin)
{
    cyhal_gpio_write(trig_pin, 0);
    cyhal_system_delay_us(2);
    cyhal_gpio_write(trig_pin, 1);
    cyhal_system_delay_us(10);
    cyhal_gpio_write(trig_pin, 0);

    uint32_t start_time = 0;
    uint32_t end_time = 0;
    const uint32_t max_wait_time = 20000;

    while (!cyhal_gpio_read(echo_pin))
    {
        cyhal_system_delay_us(1);
        start_time++;
        if (start_time > max_wait_time)
        {
            return 50;
        }
    }

    start_time = 0;
    while (cyhal_gpio_read(echo_pin))
    {
        cyhal_system_delay_us(1);
        end_time++;
        if (end_time > max_wait_time)
        {
            return 50;
        }
    }

    float distance = (end_time) * 0.0343 / 2;
    return distance;
}

// ----------------------------- Motor Control Functions ----------------------
void stop_motor(void)
{
    cyhal_pwm_set_duty_cycle(&pwm_objA1, 0, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objA2, 0, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objB1, 0, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objB2, 0, 1000);
    cyhal_pwm_stop(&pwm_objA1);
    cyhal_pwm_stop(&pwm_objA2);
    cyhal_pwm_stop(&pwm_objB1);
    cyhal_pwm_stop(&pwm_objB2);
}

void move_forward(int speed, uint32_t meters) {
    if (stopMotors) return;

    uint32_t ticks_to_move = meters * TICKS_PER_METER;
    if (speed < 0) speed = 0;
    else if (speed > 100) speed = 100;

    cyhal_pwm_start(&pwm_objA1);
    cyhal_pwm_start(&pwm_objA2);
    cyhal_pwm_start(&pwm_objB1);
    cyhal_pwm_start(&pwm_objB2);
    cyhal_pwm_set_duty_cycle(&pwm_objA1, speed, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objA2, 0, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objB1, speed, 1000);
    cyhal_pwm_set_duty_cycle(&pwm_objB2, 0, 1000);

    count_EncoderA = 0;
    count_EncoderB = 0;
    printf("Moving forward with speed %d for %d meters\r\n", speed, meters);

    while (count_EncoderA < ticks_to_move && count_EncoderB < ticks_to_move) {
            float distance1 = read_ultrasonic_sensor(TRIG_PIN1, ECHO_PIN1);
            float distance2 = read_ultrasonic_sensor(TRIG_PIN2, ECHO_PIN2);

            if (distance1 < 12 || distance2 < 12) {
                stop_motor();
                printf("Obstacle detected, executing avoidance...\r\n");

                if (distance1 < distance2) rotate(80, false, 90);
                else rotate(80, true, 90);

                move_forward(100, 1);
                printf("Resuming forward movement...\r\n");
                continue;
            }
            __WFI();
        }
    stop_motor();
}

void rotate(int speed, bool turn_left, uint32_t degrees) {
	if (stopMotors) return;

    uint32_t ticks_to_rotate = (degrees / 90) * TICKS_PER_90DEGREE;
    if (speed < 0) speed = 0;
    else if (speed > 100) speed = 100;


    cyhal_pwm_start(&pwm_objA1);
    cyhal_pwm_start(&pwm_objA2);
    cyhal_pwm_start(&pwm_objB1);
    cyhal_pwm_start(&pwm_objB2);

    if (turn_left)
    {
        cyhal_pwm_set_duty_cycle(&pwm_objA1, 0, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objA2, speed, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objB1, speed, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objB2, 0, 1000);
    }
    else
    {
        cyhal_pwm_set_duty_cycle(&pwm_objA1, speed, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objA2, 0, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objB1, 0, 1000);
        cyhal_pwm_set_duty_cycle(&pwm_objB2, speed, 1000);
    }

    count_EncoderA = 0;
    count_EncoderB = 0;
    printf("Rotating with speed %d for %d degrees (left: %d)\r\n", speed, degrees, turn_left);
    while (count_EncoderA < ticks_to_rotate && count_EncoderB < ticks_to_rotate)
    {
        __WFI();
    }
    stop_motor();
}

// ----------------------------- Capsense Functions -----------------------
cy_rslt_t initCapSense(void){
    cy_rslt_t result = CY_RSLT_SUCCESS;
    cy_status status = CY_RET_SUCCESS;

    const cy_stc_sysint_t CapSense_interrupt_config = {
        .intrSrc = CYBSP_CSD_IRQ,
        .intrPriority = CAPSENSE_INTR_PRIORITY
    };

    // Initialize CSD HW block
    status = Cy_CapSense_Init(&cy_capsense_context);
    if(status != CY_RET_SUCCESS){
        result = status;
        return result;
    }

    // Initialize CapSense interrupt
    Cy_SysInt_Init(&CapSense_interrupt_config, capsense_isr);
    NVIC_ClearPendingIRQ(CapSense_interrupt_config.intrSrc);
    NVIC_EnableIRQ(CapSense_interrupt_config.intrSrc);

    // Enable CapSense firmware modules
    status = Cy_CapSense_Enable(&cy_capsense_context);
    if(status != CY_RET_SUCCESS){
        result = status;
        return result;
    }

    // Initialize end of scan callback
    status = Cy_CapSense_RegisterCallback(CY_CAPSENSE_END_OF_SCAN_E, endScanCallback, &cy_capsense_context);
    if(status != CY_RET_SUCCESS){
        result = status;
        return result;
    }

    return result;
}

void processTouch(void) {
    uint32_t button0_status;
    uint32_t button1_status;
    cy_stc_capsense_touch_t *slider_touch_info;
    uint16_t slider_pos;
    uint8_t slider_touch_status;
    static uint32_t button0_status_prev = 0;
    static uint32_t button1_status_prev = 0;
    static uint16_t slider_pos_prev = 0;

    if (!scanComplete) return;
    scanComplete = false;

    button0_status = Cy_CapSense_IsSensorActive(CY_CAPSENSE_BUTTON0_WDGT_ID, CY_CAPSENSE_BUTTON0_SNS0_ID, &cy_capsense_context);
    button1_status = Cy_CapSense_IsSensorActive(CY_CAPSENSE_BUTTON1_WDGT_ID, CY_CAPSENSE_BUTTON1_SNS0_ID, &cy_capsense_context);

    slider_touch_info = Cy_CapSense_GetTouchInfo(CY_CAPSENSE_LINEARSLIDER0_WDGT_ID, &cy_capsense_context);
    slider_touch_status = slider_touch_info->numPosition;
    slider_pos = slider_touch_info->ptrPosition->x;

    if (button0_status != 0U && button0_status != button0_status_prev)
    {
        if (gesture_count < MAX_GESTURES)
        {
            gestures[gesture_count++] = MOVE_FORWARD;
            printf("Gesture recorded: Move Forward\r\n");

            cyhal_gpio_write(LED_PIN, true);
            cyhal_system_delay_ms(200);
            cyhal_gpio_write(LED_PIN, false);
        }
    }
    button0_status_prev = button0_status;

    if (button1_status != 0U && button1_status != button1_status_prev)
    {
    	btn1_pressed = true;
    }

    button1_status_prev = button1_status;

    if (slider_touch_status != 0U && slider_pos != slider_pos_prev)
    {
        if (slider_pos < SLIDER_LEFT_THRESHOLD && gesture_count < MAX_GESTURES)
        {
            gestures[gesture_count++] = ROTATE_LEFT;
            printf("Gesture recorded: Rotate Left\r\n");

            cyhal_gpio_write(LED_PIN, true);
            cyhal_system_delay_ms(200);
            cyhal_gpio_write(LED_PIN, false);
        }
        else if (slider_pos > SLIDER_RIGHT_THRESHOLD && gesture_count < MAX_GESTURES)
        {
            gestures[gesture_count++] = ROTATE_RIGHT;
            printf("Gesture recorded: Rotate Right\r\n");

            cyhal_gpio_write(LED_PIN, true);
            cyhal_system_delay_ms(200);
            cyhal_gpio_write(LED_PIN, false);
        }
    }
    slider_pos_prev = slider_pos;
}

void replayGestures(void) {
    stopMotors = false;

    while (current_gesture_index < gesture_count)
    {
        float distance1 = read_ultrasonic_sensor(TRIG_PIN1, ECHO_PIN1);
        float distance2 = read_ultrasonic_sensor(TRIG_PIN2, ECHO_PIN2);

        if (distance1 > 50) { distance1 = 50; }
        if (distance2 > 50) { distance2 = 50; }

        printf("Sensor 1 - Distance: %.2f cm | Sensor 2 - Distance: %.2f cm\r\n", distance1, distance2);
        SensorData accel, gyro;

        read_mpu6050_data(&mI2C, &accel, &gyro);
        check_movements(accel, gyro);

        if (distance1 < 12 || distance2 < 12)
        {
            stop_motor();
            printf("Obstacle detected during gesture replay. Executing avoidance...\r\n");

            if (distance1 < distance2)
            {
                rotate(80, false, 90);
            }
            else
            {
                rotate(80, true, 90);
            }
            move_forward(100, 1);
        }

        switch (gestures[current_gesture_index])
        {
            case MOVE_FORWARD:
                move_forward(100, 1);
                break;
            case ROTATE_LEFT:
                rotate(80, true, 90);
                break;
            case ROTATE_RIGHT:
                rotate(80, false, 90);
                break;
            default:
                break;
        }
        current_gesture_index++;
    }
    current_gesture_index = 0;
    gesture_count = 0;
}


static void capsense_isr(void){
    Cy_CapSense_InterruptHandler(CYBSP_CSD_HW, &cy_capsense_context);
}


void endScanCallback(cy_stc_active_scan_sns_t * ptrActiveScan){
    scanComplete = true;
}
