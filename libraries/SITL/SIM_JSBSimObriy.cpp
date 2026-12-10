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
  simulator connector for Obriy
*/

#include "SIM_JSBSimObriy.h"
#include "SIM_JSBSim.h"

#if HAL_SIM_JSBSIM_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "picojson.h"

#include <stddef.h>
#include <errno.h>
#include <cstring>

namespace{
// --- Helper function to parse 3D arrays ---
Vector3f parse_vector3(const picojson::value& v) {
    Vector3f vec = {0, 0, 0};
    if (v.is<picojson::array>()) {
        const auto& arr = v.get<picojson::array>();
        if (arr.size() >= 3) {
            vec.x = static_cast<float>(arr[0].get<double>());
            vec.y = static_cast<float>(arr[1].get<double>());
            vec.z = static_cast<float>(arr[2].get<double>());
        }
    }
    return vec;
}
}


extern const AP_HAL::HAL& hal;

namespace SITL {

// the asprintf() calls are not worth checking for SITL
#pragma GCC diagnostic ignored "-Wunused-result"

JSBSimObriy::JSBSimObriy(const char *frame_str) :
    Aircraft(frame_str),
    sock(true)
{

}

/*
  receive one sensor packet, discarding datagrams sent by anything but the simulator
 */
ssize_t JSBSimObriy::recv_sensors(uint32_t timeout_ms)
{
    while (true) {
        const ssize_t ret = sock.recv(sensor_buffer, sizeof(sensor_buffer) - 1, timeout_ms);
        if (ret <= 0) {
            return ret;
        }
        uint32_t src_addr = 0;
        uint16_t src_port = 0;
        // the source port is not checked, it is not the control port the servos are sent to
        if (sim_addr == UnknownAddress ||
            (sock.last_recv_address(src_addr, src_port) && src_addr == sim_addr)) {
            return ret;
        }
    }
}

/*
  receive an update from the FDM
  This is a blocking function
 */
void JSBSimObriy::recv_fdm(const sitl_input &input)
{
      // Receive sensor packet
    constexpr uint32_t sensor_timeout_ms = 100;
    constexpr uint32_t no_timeout = 0;
    auto ret = recv_sensors(sensor_timeout_ms);
    
    uint32_t wait_ms = 0;
    while (ret <= 0) {
        ret = recv_sensors(sensor_timeout_ms);
        wait_ms += sensor_timeout_ms;

        // if no sensor message is received after 1 second, resend servos
        // this helps if messages are lost on the way, and both ap & airsim are waiting for each ther
        if (wait_ms > 1000) {
            wait_ms = 0;
            printf("no sensor message received in last 1s, error - %s, resending servos\n", strerror(errno));
            send_servos(input);
        }
    }
    //drain socket
    while (true) {
        auto next_ret = recv_sensors(no_timeout);
        if (next_ret > 0) {
            ret = next_ret;
        } else {
            break;
        }
    }

    sensor_buffer[ret] = '\0';
    parse_sensors(reinterpret_cast<const char*>(sensor_buffer));
    
    accel_body = state.imu.linear_acceleration;
    
    gyro = state.imu.angular_velocity;
    
    velocity_ef = state.velocity.world_linear_velocity;
    
    location.lat = state.gps.lat * 1.0e7;
    location.lng = state.gps.lon * 1.0e7;
    location.alt = state.gps.alt * 100.0f;
    
    position = origin.get_distance_NED_double(location);

    dcm.from_euler(DEG_TO_RAD_DOUBLE * state.pose.roll, DEG_TO_RAD_DOUBLE * state.pose.pitch, DEG_TO_RAD_DOUBLE * state.pose.yaw);

    airspeed = state.velocity.calibrated_airspeed;
    airspeed_pitot = airspeed;
    std::copy_n(state.engine.rpm, MaxRpmChannels, rpm);
    
    // Update RC input, max 16 channels
    rcin_chan_count = MaxRcChannels;
    std::copy_n(state.rc.rc_channels, MaxRcChannels, rcin);
    rcin_valid = state.rc.rc_valid;
    // update magnetic field
    update_mag_field_bf();
    if (last_timestamp) {
        int deltat = state.timestamp - last_timestamp;
        time_now_us += deltat;
    }

    last_timestamp = state.timestamp;
}

/*
  update the JSBSim simulation by one time step
 */
void JSBSimObriy::update(const struct sitl_input &input)
{
    send_servos(input);
    recv_fdm(input);
    adjust_frame_time(rate_hz);
    sync_frame_time();
}

void JSBSimObriy::set_interface_ports(const char* address, const int port_in, const int port_out)
{
    // listen on every interface: when the simulator runs on another host, the local address to
    // listen on is not known here. recv_sensors() drops datagrams from any other sender.
	if (!sock.bind("0.0.0.0", port_in)) {
		printf("Unable to bind JSBSimObriy sensor_in socket at port %u - Error: %s\n",
				 port_in, strerror(errno));
		return;
	}
	printf("Bind SITL sensor input at %s:%u\n", "127.0.0.1", port_in);
	sock.set_blocking(false);
	sock.reuseaddress();

	sim_ip = address;
	sim_addr = SocketAPM_native::inet_str_to_addr(address);
	sim_control_port = port_out;
	sim_sensor_port = port_in;

	printf("JSBSim control interface set to %s:%u\n", sim_ip, sim_control_port); }

bool JSBSimObriy::parse_sensors(const char *json_str)
{
    picojson::value v;
    std::string err = picojson::parse(v, json_str, json_str + strlen(json_str));

    if (!err.empty()) {
        return false;
    }

    if (!v.is<picojson::object>()) {
        return false;
    }

    const auto& root = v.get<picojson::object>();
    // ---------------------------------------------------------
    // 1. Timestamp
    // ---------------------------------------------------------
    if (root.count("timestamp")) {
        // 'state' is the class member variable now
        state.timestamp = static_cast<uint64_t>(root.at("timestamp").get<double>());
    }

    // ---------------------------------------------------------
    // 2. IMU
    // ---------------------------------------------------------
    if (root.count("imu")) {
        const auto& imu = root.at("imu").get<picojson::object>();
        if (imu.count("angular_velocity"))
            state.imu.angular_velocity = parse_vector3(imu.at("angular_velocity"));
        if (imu.count("linear_acceleration"))
            state.imu.linear_acceleration = parse_vector3(imu.at("linear_acceleration"));
    }

    // ---------------------------------------------------------
    // 3. Pose
    // ---------------------------------------------------------
    if (root.count("pose")) {
        const auto& pose = root.at("pose").get<picojson::object>();
        if (pose.count("pitch")) state.pose.pitch = static_cast<float>(pose.at("pitch").get<double>());
        if (pose.count("roll"))  state.pose.roll  = static_cast<float>(pose.at("roll").get<double>());
        if (pose.count("yaw"))   state.pose.yaw   = static_cast<float>(pose.at("yaw").get<double>());
    }

    // ---------------------------------------------------------
    // 4. GPS
    // ---------------------------------------------------------
    if (root.count("gps")) {
        const auto& gps = root.at("gps").get<picojson::object>();
        if (gps.count("lat")) state.gps.lat = gps.at("lat").get<double>();
        if (gps.count("lon")) state.gps.lon = gps.at("lon").get<double>();
        if (gps.count("alt")) state.gps.alt = gps.at("alt").get<double>();
    }

    // ---------------------------------------------------------
    // 5. Velocity
    // ---------------------------------------------------------
    if (root.count("velocity")) {
        const auto& vel = root.at("velocity").get<picojson::object>();
        if (vel.count("world_linear_velocity"))
            state.velocity.world_linear_velocity = parse_vector3(vel.at("world_linear_velocity"));
    }

    // ---------------------------------------------------------
    // 6. GPS Num Sats
    // ---------------------------------------------------------
    if (root.count("gps_numsats")) {
        const auto& sats = root.at("gps_numsats").get<picojson::object>();
        if (sats.count("gps1_sats")) state.gps_numsats.gps1 = static_cast<uint64_t>(sats.at("gps1_sats").get<double>());
        if (sats.count("gps2_sats")) state.gps_numsats.gps2 = static_cast<uint64_t>(sats.at("gps2_sats").get<double>());
    }

    // ---------------------------------------------------------
    // 7. RC
    // ---------------------------------------------------------
    if (root.count("rc")) {
        const auto& rc = root.at("rc").get<picojson::object>();
        
        // Bool valid check
        if (rc.count("valid")) {
            const auto& validVal = rc.at("valid");
            if (validVal.is<bool>()) 
                state.rc.rc_valid = validVal.get<bool>();
            else if (validVal.is<double>()) {
                state.rc.rc_valid = (validVal.get<double>() > 0.0);
            }
        }

       if (rc.count("channels") && rc.at("channels").is<picojson::array>()) {
            const auto& arr = rc.at("channels").get<picojson::array>();
            size_t i = 0;
            for (const auto& val : arr) {
                if(i < 16)
                    state.rc.rc_channels[i++] = static_cast<float>(val.get<double>());
                else
                    break;
            }
        }
    }

    // ---------------------------------------------------------
    // 8. Battery
    // ---------------------------------------------------------
    if (root.count("battery")) {
        const auto& bat = root.at("battery").get<picojson::object>();
        if (bat.count("voltage"))    state.battery.voltage    = static_cast<float>(bat.at("voltage").get<double>());
        if (bat.count("current"))    state.battery.current    = static_cast<float>(bat.at("current").get<double>());
        if (bat.count("percentage")) state.battery.percentage = static_cast<float>(bat.at("percentage").get<double>());
    }

    // ---------------------------------------------------------
    // 9. Engine
    // ---------------------------------------------------------
    if (root.count("engine")) {
        const auto& engine = root.at("engine").get<picojson::object>();
        if (engine.find("rpms") != engine.end()) {
            const auto& arr = engine.at("rpms").get<picojson::array>();
            size_t i = 0u;
            for (const auto& val : arr) {
                if(i < 32)
                    state.engine.rpm[i++] = static_cast<float>(val.get<double>());
            }
        }
    }
    // ---------------------------------------------------------
    // 10. Airspeed
    // ---------------------------------------------------------
    if(root.count("airspeed"))
    {
        const auto& airspeed_obj = root.at("airspeed").get<picojson::object>();
        if (airspeed_obj.count("true_airspeed")) {
            state.velocity.airspeed = static_cast<float>(airspeed_obj.at("true_airspeed").get<double>());
        }

        if (airspeed_obj.count("calibrated_airspeed")) {
            state.velocity.calibrated_airspeed = static_cast<float>(airspeed_obj.at("calibrated_airspeed").get<double>());
        }
    }
    return true;
}

void JSBSimObriy::send_servos(const sitl_input& input)
{
    servo_packet pkt;

    pkt.surface_controls[0] = filtered_servo_angle(input, 0); // Aileron
    pkt.surface_controls[1] = filtered_servo_angle(input, 1); // Elevator
    pkt.surface_controls[2] = filtered_servo_range(input, 2); // Throttle
    pkt.surface_controls[3] = filtered_servo_angle(input, 3); // Rudder

    static constexpr int kObriyJSBSimServoCount = 16;
    std::copy_n(input.servos, kObriyJSBSimServoCount, pkt.pwm);

    auto send_ret = sock.sendto(&pkt, sizeof(pkt), sim_ip, sim_control_port);
	if (send_ret != sizeof(pkt)) {
		if (send_ret <= 0) {
			printf("Unable to send servo output to %s:%u - Error: %s, Return value: %ld\n",
                   sim_ip, sim_control_port, strerror(errno), (long)send_ret);
		} else {
			printf("Sent %ld bytes instead of %lu bytes\n", (long)send_ret, (unsigned long)sizeof(pkt));
		}
	}
}
} // namespace SITL

#endif  // HAL_SIM_JSBSIM_ENABLED
