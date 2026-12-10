#include "AP_Airspeed_SITL_Obriy.h"

#if AP_AIRSPEED_SITL_ENABLED

#include <SITL/SITL.h>

bool AP_Airspeed_SITL_Obriy::init(void)
{
    /*
      this sensor uses zero offset and skips cal
     */
    set_use_zero_offset();
    set_skip_cal();
    set_offset(0);

    return true;
}

bool AP_Airspeed_SITL_Obriy::get_airspeed(float& airspeed)
{
    airspeed = AP::sitl()->state.airspeed;

    return true;
}

#endif // AP_AIRSPEED_SITL_ENABLED
