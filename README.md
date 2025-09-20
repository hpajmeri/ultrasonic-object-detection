# UDAR: Ultrasonic Detection And Ranging System

## Technical Overview
UDAR is an STM32F401RE-based scanning system implementing dual-servo control with ultrasonic ranging for autonomous object detection and targeting. The system employs PWM-driven servo control, UART-based ultrasonic sensor communication, and precise timing for distance measurements.

## System Architecture

### Hardware Configuration
- MCU: STM32F401RE (84MHz, ARM Cortex-M4)
- Servos: 
  - Horizontal: 180° range (PWM: 500-2500μs)
  - Vertical: 30° range (-15° to +15°)
- Sensor: US-100 Ultrasonic Module
  - Range: 2-400cm
  - Resolution: 1mm
  - UART Protocol (9600 baud)
- Targeting: 5mW Laser Module
- Power Requirements:
  - Logic: 3.3V (MCU)
  - Servos/Sensor: 5V
  - Current: ~500mA peak

### Peripheral Configuration
| Component | Configuration | Parameters |
|-----------|--------------|------------|
| TIM2 | PWM Generator | 16-bit, 50Hz (20ms) |
| UART1 | Sensor Comm | 9600-8N1 |
| UART6 | Debug Output | 115200-8N1 |
| ADC1 | Position Feedback | 8-bit Resolution |

### GPIO Mapping
```c
#define USART_TX_Pin GPIO_PIN_2
#define USART_RX_Pin GPIO_PIN_3
#define LED_2_Pin    GPIO_PIN_5
#define X_input_Pin  GPIO_PIN_4
#define Y_input_Pin  GPIO_PIN_1
#define LASERn_Pin   GPIO_PIN_15
#define BLUE_Pin     GPIO_PIN_8
#define GREEN_Pin    GPIO_PIN_11
#define RED_Pin      GPIO_PIN_12
```

## Core System Functions

### Initialization
```c
void SystemInit(void) {
    // Clock: HSI 16MHz, PLL → 84MHz
    // Peripherals: ADC1, TIM2, UART1/2/6
    // GPIO: PA0/1 (PWM), PB10/11 (US), PC13 (Laser)
}
```

### Servo Control
```c
// PWM Parameters
#define SERVO_FREQ     50      // 50Hz PWM
#define SERVO_MIN      500     // 0° position (μs)
#define SERVO_MAX      2500    // 180° position (μs)
#define SERVO_CENTER   1500    // 90° position (μs)
```

### Distance Measurement Protocol
1. Send command byte (0x55)
2. Wait for 2-byte response
3. Distance = (byte1 << 8) | byte2
4. Add 50mm offset compensation

### Scanning Algorithm
```c
volatile uint16_t distance;     // Current distance
int minDistance = 99999;       // Nearest object
int startOfObject = 0;         // Object edge detection
int widthOfObject = 99999;     // Object size tracking
int currDegrees = 0;           // Current angle
int beginObjectPWM = 0;        // Object start position
```

### Performance Specifications
- Angular Resolution: 2° increments
- Distance Range: 20-4000mm
- Scan Time: ~3s (full sweep)
- Target Acquisition: <500ms
- Position Accuracy: ±1° (servo)
- Distance Accuracy: ±1mm (sensor)

## Operating Sequence

1. System Initialization
   - Configure clock system (84MHz)
   - Initialize peripherals
   - Set servo neutral positions

2. Scanning Cycle
   - Horizontal sweep (0° → 180°)
   - 2° step intervals
   - Distance measurement at each point
   - Edge detection for object width

3. Object Detection
   - Continuous distance monitoring
   - Minimum distance tracking
   - Object width calculation
   - Center point determination

4. Target Acquisition
   - Calculate optimal position
   - Position servos to target
   - Activate laser indicator (3 pulses)

## Development Environment
- STM32CubeIDE 1.11.0
- STM32F4 HAL Drivers
- Compiler: ARM GCC
- Debug: ST-LINK V2