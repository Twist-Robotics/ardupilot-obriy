/*
  Obriy SITL airspeed backend - a perfect airspeed sensor
 */
#pragma once

#include "AP_Airspeed_config.h"

#if AP_AIRSPEED_SITL_ENABLED

#include "AP_Airspeed_SITL.h"

class AP_Airspeed_SITL_Obriy : public AP_Airspeed_SITL
{
public:

    using AP_Airspeed_SITL::AP_Airspeed_SITL;

    bool init(void) override;

    // true if sensor reads airspeed directly, not via pressure
    bool has_airspeed() override { return true; }

    // return airspeed in m/s if available
    bool get_airspeed(float& airspeed) override;
private:
};

#endif // AP_AIRSPEED_SITL_ENABLED
