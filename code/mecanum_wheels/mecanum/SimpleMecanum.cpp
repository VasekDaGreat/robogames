#include "SimpleMecanum.h"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <math.h>
#include <util/atomic.h>

#if !defined(__AVR_ATmega168__) && !defined(__AVR_ATmega328P__)
#error "SimpleMecanum uses the pin layout of classic ATmega168/328P Arduino boards."
#endif

namespace {
using Drive = SimpleMecanum;

struct WheelPins {
    uint8_t pwm;
    uint8_t dir;
    uint8_t encoderA;
    uint8_t encoderB;
    bool forwardHigh;
};

// Original wheel1 through wheel4, in the same order as Drive::Wheel.
const WheelPins pins[] = {
    {11, 12, A0, A1, true},
    {3,  2,  4,  5,  true},
    {10, 7,  A4, A5, false},
    {9,  8,  A2, A3, false},

};

volatile uint32_t ticks[4] = {};
volatile uint8_t previousC;
volatile uint8_t previousD;

double clampFraction(double fraction) {
    if (isnan(fraction)) return 0;
    return constrain(fraction, -1.0, 1.0);
}

void countTick(Drive::Wheel wheel, bool encoderBHigh) {
    // At an A rising edge, B high matches DIR high in the original encoder logic.
    if (encoderBHigh == pins[wheel].forwardHigh) {
        ++ticks[wheel];
    } else {
        --ticks[wheel];
    }
}
}

ISR(PCINT1_vect) {
    const uint8_t current = PINC;
    const uint8_t rising = current & ~previousC;
    previousC = current;
    if (rising & _BV(PC0)) countTick(Drive::RearLeft, current & _BV(PC1));
    if (rising & _BV(PC2)) countTick(Drive::RearRight, current & _BV(PC3));
    if (rising & _BV(PC4)) countTick(Drive::FrontRight, current & _BV(PC5));
}

ISR(PCINT2_vect) {
    const uint8_t current = PIND;
    const uint8_t rising = current & ~previousD;
    previousD = current;
    if (rising & _BV(PD4)) countTick(Drive::FrontLeft, current & _BV(PD5));
}

void SimpleMecanum::begin() {
    for (const WheelPins& wheel : pins) {
        analogWrite(wheel.pwm, 0);
        pinMode(wheel.dir, OUTPUT);
        pinMode(wheel.encoderA, INPUT);
        pinMode(wheel.encoderB, INPUT);
    }

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        // Keep the original sketch's PWM frequency without changing Timer0.
        TCCR1B = (TCCR1B & 0xF8) | _BV(CS10);
        TCCR2B = (TCCR2B & 0xF8) | _BV(CS20);

        for (auto& count : ticks) count = 0;
        previousC = PINC;
        previousD = PIND;
        PCMSK1 |= _BV(PCINT8) | _BV(PCINT10) | _BV(PCINT12);
        PCMSK2 |= _BV(PCINT20);
        PCIFR = _BV(PCIF1) | _BV(PCIF2);
        PCICR |= _BV(PCIE1) | _BV(PCIE2);
    }
}

void SimpleMecanum::move(double forward, double sideways, double rotate) {
    forward = clampFraction(forward);
    sideways = clampFraction(sideways);
    rotate = clampFraction(rotate);

    const double speeds[] = {
        forward + sideways + rotate,
        forward - sideways + rotate,
        forward + sideways - rotate,
        forward - sideways - rotate,
    };

    double peak = 1.0;
    for (double speed : speeds) {
        if (fabs(speed) > peak) peak = fabs(speed);
    }

    const double scale = 1.0 / peak;
    for (uint8_t wheel = FrontLeft; wheel <= FrontRight; ++wheel) {
        move(static_cast<Wheel>(wheel), speeds[wheel] * scale);
    }
}

void SimpleMecanum::move(Wheel wheel, double fraction) {
    if (wheel > FrontRight) return;

    const auto& motor = pins[wheel];
    const double speed = clampFraction(fraction);
    const uint8_t pwm = static_cast<uint8_t>(fabs(speed) * 255.0 + 0.5);
    const uint8_t direction = (speed > 0) == motor.forwardHigh ? HIGH : LOW;

    if (pwm != 0 && digitalRead(motor.dir) != direction) {
        analogWrite(motor.pwm, 0);
        digitalWrite(motor.dir, direction);
    }
    analogWrite(motor.pwm, pwm);
}

int32_t SimpleMecanum::getEncoder(Wheel wheel) const {
    if (wheel > FrontRight) return 0;

    uint32_t count;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = ticks[wheel];
    }
    return static_cast<int32_t>(count);
}
