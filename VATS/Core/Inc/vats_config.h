/*
 * vats_config.h
 *
 * Wspólne stałe konfiguracyjne VATS. Wszystkie wartości oznaczone
 * "NIEZWERYFIKOWANE" trzeba potwierdzić pomiarem na sprzęcie.
 */

#ifndef INC_VATS_CONFIG_H_
#define INC_VATS_CONFIG_H_

typedef enum {
    WHEEL_LEFT  = 0,   /* kanał A TB6612, enkoder TIM3 */
    WHEEL_RIGHT = 1,   /* kanał B TB6612, enkoder TIM8 */
    WHEEL_COUNT = 2
} Wheel;

/* ---------------- Timing ---------------- */
#define CONTROL_PERIOD_MS        20U    /* okres pętli regulacji prędkości */
#define TELEMETRY_PERIOD_MS      100U   /* okres wysyłania telemetrii */

/* ---------------- Enkodery ----------------
 * Liczniki w trybie TIM_ENCODERMODE_TI1 (zliczanie zboczy jednego kanału, x2).
 * ENCODER_CPR = impulsy licznika na 1 obrót koła (wału za przekładnią 50:1).
 * ZMIERZONE 2026-11-30: 10 obrotów ręką -> L 7187, R 7136 => ~716.
 */
#define ENCODER_CPR              716.0f
#define ENCODER_L_INVERT         1      /* 1 = odwróć znak lewego enkodera */
#define ENCODER_R_INVERT         0      /* 1 = odwróć znak prawego enkodera */

/* ---------------- Silniki ----------------
 * MOTOR_MAX_RPM: maksymalna zadawana prędkość koła [RPM].
 * ZMIERZONE 2026-11-30 (PWM:1000, koła w powietrzu, 2S naładowane):
 * L ~386, R ~378 RPM. Przyjęte 340 – zapas na obciążenie i spadek napięcia,
 * żeby regulator zawsze mógł dogonić zadaną prędkość.
 */
#define MOTOR_MAX_RPM            340.0f
#define MOTOR_DUTY_MAX           1000U  /* TIM1 ARR = 999 -> CCR 1000 = 100% */
#define MOTOR_DUTY_MIN           100U   /* offset strefy martwej (feedforward) */
#define MOTOR_DIR_CHANGE_RPM     12.0f  /* zmiana kierunku dopiero poniżej tej prędkości */
/* Komenda S:<n> to prędkość w skali 0..SPEED_CMD_FULL_SCALE (ESP wysyła
 * map(procent, 0, 100, 0, 300)). STM przelicza ją liniowo na 0..MOTOR_MAX_RPM,
 * więc 100% w aplikacji = pełna prędkość, a nie nasycenie już przy ~35%. */
#define SPEED_CMD_FULL_SCALE     300U
#define MOTOR_L_INVERT           1      /* 1 = lewy silnik kręci się odwrotnie do DIR */
#define MOTOR_R_INVERT           0      /* 1 = prawy silnik kręci się odwrotnie do DIR */

/* ---------------- Regulator prędkości (PI) ----------------
 * Jednostki: wejście RPM, wyjście jednostki duty 0..MOTOR_DUTY_MAX.
 * Przeskalowane x(716/2000) po zmianie CPR – to samo zachowanie co przy
 * teście z CPR 2000 (wtedy KP 11.5, KI 40). Do strojenia.
 */
#define SPEED_KP                 4.1f   /* duty / RPM */
#define SPEED_KI                 14.3f  /* duty / (RPM * s) */
#define SPEED_KD                 0.0f   /* duty * s / RPM, D liczone z pomiaru */

/* ---------------- Serwo SG90 ----------------
 * Kąt w konwencji aplikacji: 0..180, 90 = prosto.
 * SERVO_ANGLE_MIN/MAX: mechaniczne limity skrętu – NIEZWERYFIKOWANE,
 * ustaw po sprawdzeniu, gdzie drążki/zwrotnice dochodzą do oporu.
 */
#define SERVO_PULSE_MIN_US       1000   /* impuls dla kąta 0 */
#define SERVO_PULSE_MAX_US       2000   /* impuls dla kąta 180 */
#define SERVO_CENTER_TRIM_US     0      /* korekta środka, jeśli koła nie są prosto przy 90 */
#define SERVO_ANGLE_CENTER       90
#define SERVO_ANGLE_MIN          45
#define SERVO_ANGLE_MAX          135

#endif /* INC_VATS_CONFIG_H_ */
