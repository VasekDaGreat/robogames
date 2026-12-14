#pragma once

#include <stdint.h>

class SimpleMecanum {
public:
    enum Wheel : uint8_t { FrontLeft, RearLeft, RearRight, FrontRight };

    void begin();
    void move(double forward, double sideways, double rotate);
    void move(Wheel wheel, double percentage);
    int32_t getEncoder(Wheel wheel) const;
    void stop(){move(0,0,0);}
};
