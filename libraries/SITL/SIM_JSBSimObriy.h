/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  simulator connection for Obriy
*/

#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef HAL_SIM_JSBSIM_ENABLED
#define HAL_SIM_JSBSIM_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

#if HAL_SIM_JSBSIM_ENABLED

#include <AP_HAL/utility/Socket_native.h>

#include "SIM_Aircraft.h"

namespace SITL {

/*
  a JsbsimObriy simulator
 */
class JSBSimObriy : public Aircraft {
public:
    JSBSimObriy(const char *frame_str);

    /* update model by one time step */
    void update(const struct sitl_input &input) override;

    /* static object creator */
    static Aircraft *create(const char *frame_str) {
        return new JSBSimObriy(frame_str);
    }

    void set_interface_ports(const char* address, const int port_in, const int port_out) override;

private:
    ssize_t recv_sensors(uint32_t timeout_ms);
    void recv_fdm(const sitl_input& input);
    bool parse_sensors(const char *json);
    void send_servos(const  sitl_input &input);

private:
    static constexpr size_t MaxRcChannels = 16;
    static constexpr size_t MaxRpmChannels = 32;
    struct {
        uint64_t timestamp;
        struct {
            Vector3f angular_velocity;
            Vector3f linear_acceleration;
        } imu;
        struct {
            double lat, lon, alt;
        } gps;
        struct {
            float roll, pitch, yaw;
        } pose;
        struct {
            Vector3f world_linear_velocity;
            float calibrated_airspeed;
            float airspeed;
        } velocity;
        struct {
            struct vector3f_array points;
        } lidar;
        struct {
            float rc_channels[MaxRcChannels];
            bool rc_valid;
        } rc;
        struct {
            struct float_array rng_distances;
        } rng;
        struct {
            float voltage, current, percentage;
        } battery;
        struct {
            uint64_t gps1, gps2;
        } gps_numsats;
        struct {
            float rpm[MaxRpmChannels];
        } engine;
    } state;

  struct servo_packet {
        float    surface_controls[4]; // aileron, elevator, throttle, rudder
        uint16_t pwm[16];
    };

    const char *sim_ip = "127.0.0.1";
    // the simulator address as a number, to tell its packets from any other sender's. An address
    // that is not a numeric IPv4 one leaves it unknown, and then every sender is accepted
    static constexpr uint32_t UnknownAddress = 0;
    uint32_t sim_addr = UnknownAddress;
    uint16_t sim_sensor_port = 9003;
    uint16_t sim_control_port = 9002;

    SocketAPM_native sock;

    uint64_t last_timestamp = 0;

    uint8_t sensor_buffer[65000];
    uint32_t sensor_buffer_len;
};


} // namespace SITL

#endif  // HAL_SIM_JSBSIM_ENABLED
