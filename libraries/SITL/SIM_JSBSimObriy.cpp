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

#include <AP_JSON/AP_JSON.h>

#include <stddef.h>
#include <errno.h>
#include <cstring>
#include <algorithm>

namespace{
using JsonObject = AP_JSON::value::object;
using JsonArray = AP_JSON::value::array;

// AP_JSON::value::get() reads the union without checking the type, so every access below goes
// through one of these helpers: they leave the target untouched when a key is missing or holds
// a value of another type, which keeps a malformed packet from corrupting the state or crashing.
// The key and index forms of get() do handle a missing key and an index out of range, but they
// still assume the type of the value they are called on, so the callers check it at every level

// the value the key holds, or nullptr when the key is missing or holds a value of another type
template <typename T>
const AP_JSON::value *value_at(const AP_JSON::value& obj, const char* key) {
    const AP_JSON::value& val = obj.get(key);
    return val.is<T>() ? &val : nullptr;
}

// the number the value holds, or "fallback" when it holds something else
double number_or(const AP_JSON::value& val, double fallback) {
    return val.is<double>() ? val.get<double>() : fallback;
}

template <typename T>
void set_number(const AP_JSON::value& obj, const char* key, T& out) {
    out = static_cast<T>(number_or(obj.get(key), out));
}

// unsigned target: casting a negative, NaN or out of range double to it would be undefined
void set_number(const AP_JSON::value& obj, const char* key, uint64_t& out) {
    const double number = number_or(obj.get(key), -1.0);
    // both comparisons are false for NaN, the second one also for infinity and for 2^64, which
    // is what UINT64_MAX rounds to as a double
    if (number >= 0 && number < static_cast<double>(UINT64_MAX)) {
        out = static_cast<uint64_t>(number);
    }
}

// --- Helper function to parse arrays of numbers, Vector3f included ---
// takes at most "len" elements and keeps the ones the array does not provide,
// returning how many it took
template <typename T>
uint8_t set_numbers(const AP_JSON::value& obj, const char* key, T& out, uint8_t len) {
    const AP_JSON::value *arr = value_at<JsonArray>(obj, key);
    if (arr == nullptr) {
        return 0;
    }
    uint8_t count = 0;
    for (; count < len && arr->contains(count); count++) {
        out[count] = static_cast<float>(number_or(arr->get(count), out[count]));
    }
    return count;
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
    state.rng.rng_distances.data = nullptr;
    state.rng.rng_distances.length = 0;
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

    // The aircraft's battery as the simulator sends it. A dead pack (0 V) is passed as 0.01 V: at 0 V SITL would
    // simulate a battery of its own instead.
    if (state.battery.voltage >= 0.f) {
        battery_voltage = MAX(state.battery.voltage, 0.01f);
        battery_current = MAX(state.battery.current, 0.f);
    }
    
    // Update RC input, max 16 channels
    const uint8_t input_frame_channel_count = state.rc.rc_channel_count;
    const bool input_channels_have_data = input_frame_channel_count > 0 && input_frame_channel_count <= MaxRcChannels;
    const bool input_channels_marked_valid = state.rc.rc_valid;
    rcin_valid = input_channels_marked_valid && input_channels_have_data;
    rcin_chan_count = rcin_valid ? input_frame_channel_count : 0;
    std::copy_n(state.rc.rc_channels, rcin_chan_count, rcin);

    // Update Rangefinder data, max sensors limit as defined
    uint8_t rng_sensor_count = MIN(state.rng.rng_distances.length, ARRAY_SIZE(rangefinder_m));
    for (uint8_t i=0; i<rng_sensor_count; i++)
    {
        rangefinder_m[i] = state.rng.rng_distances.data[i];
    }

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
    AP_JSON::value v;
    std::string err = AP_JSON::parse(v, std::string{json_str, strlen(json_str)});

    if (!err.empty()) {
        return false;
    }

    if (!v.is<JsonObject>()) {
        return false;
    }

    // ---------------------------------------------------------
    // 1. Timestamp
    // ---------------------------------------------------------
    // 'state' is the class member variable now
    set_number(v, "timestamp", state.timestamp);

    // ---------------------------------------------------------
    // 2. IMU
    // ---------------------------------------------------------
    if (const AP_JSON::value *imu = value_at<JsonObject>(v, "imu")) {
        set_numbers(*imu, "angular_velocity", state.imu.angular_velocity, 3);
        set_numbers(*imu, "linear_acceleration", state.imu.linear_acceleration, 3);
    }

    // ---------------------------------------------------------
    // 3. Pose
    // ---------------------------------------------------------
    if (const AP_JSON::value *pose = value_at<JsonObject>(v, "pose")) {
        set_number(*pose, "pitch", state.pose.pitch);
        set_number(*pose, "roll",  state.pose.roll);
        set_number(*pose, "yaw",   state.pose.yaw);
    }

    // ---------------------------------------------------------
    // 4. GPS
    // ---------------------------------------------------------
    if (const AP_JSON::value *gps = value_at<JsonObject>(v, "gps")) {
        set_number(*gps, "lat", state.gps.lat);
        set_number(*gps, "lon", state.gps.lon);
        set_number(*gps, "alt", state.gps.alt);
    }

    // ---------------------------------------------------------
    // 5. Velocity
    // ---------------------------------------------------------
    if (const AP_JSON::value *vel = value_at<JsonObject>(v, "velocity")) {
        set_numbers(*vel, "world_linear_velocity", state.velocity.world_linear_velocity, 3);
    }

    // ---------------------------------------------------------
    // 6. GPS Num Sats
    // ---------------------------------------------------------
    if (const AP_JSON::value *sats = value_at<JsonObject>(v, "gps_numsats")) {
        set_number(*sats, "gps1_sats", state.gps_numsats.gps1);
        set_number(*sats, "gps2_sats", state.gps_numsats.gps2);
    }

    // ---------------------------------------------------------
    // 7. RC
    // ---------------------------------------------------------
    if (const AP_JSON::value *rc = value_at<JsonObject>(v, "rc")) {

        // Bool valid check
        const AP_JSON::value& valid = rc->get("valid");
        if (valid.is<bool>()) {
            state.rc.rc_valid = valid.get<bool>();
        } else if (valid.is<double>()) {
            state.rc.rc_valid = (valid.get<double>() > 0.0);
        }

        // re-count available channels on each frame, as RC may be disconnected abruptly
        state.rc.rc_channel_count = set_numbers(*rc, "channels", state.rc.rc_channels, MaxRcChannels);
    }

    // ---------------------------------------------------------
    // 8. Battery (-1: not sent)
    // ---------------------------------------------------------
    constexpr float not_sent = -1.f;
    state.battery.voltage = not_sent;
    state.battery.current = not_sent;
    if (const AP_JSON::value *bat = value_at<JsonObject>(v, "battery")) {
        set_number(*bat, "voltage",    state.battery.voltage);
        set_number(*bat, "current",    state.battery.current);
        set_number(*bat, "percentage", state.battery.percentage);
    }

    // ---------------------------------------------------------
    // 9. Engine
    // ---------------------------------------------------------
    if (const AP_JSON::value *engine = value_at<JsonObject>(v, "engine")) {
        set_numbers(*engine, "rpms", state.engine.rpm, MaxRpmChannels);
    }
    // ---------------------------------------------------------
    // 10. Airspeed
    // ---------------------------------------------------------
    if (const AP_JSON::value *airspeed_obj = value_at<JsonObject>(v, "airspeed")) {
        set_number(*airspeed_obj, "true_airspeed", state.velocity.airspeed);
        set_number(*airspeed_obj, "calibrated_airspeed", state.velocity.calibrated_airspeed);
    }

    // ---------------------------------------------------------
    // 11. Rangefinders
    // ---------------------------------------------------------
    // Update Rangefinder data, max sensors limit as defined
    if (const AP_JSON::value *rng_obj = value_at<JsonObject>(v, "rng")) {
        if (const AP_JSON::value *rng = value_at<JsonArray>(*rng_obj, "distances")) {
            const uint8_t count = static_cast<uint8_t>(MIN(rng->get<JsonArray>().size(),
                                                           ARRAY_SIZE(rangefinder_m)));
            auto& distances = state.rng.rng_distances;
            if (count > distances.length) {
                float *data = (float *)realloc(distances.data, sizeof(float) * count);
                if (data != nullptr) {
                    distances.data = data;
                    distances.length = count;
                }
            } else {
                distances.length = count;
            }
            set_numbers(*rng_obj, "distances", distances.data, distances.length);
        }
    }
    return true;
}

void JSBSimObriy::send_servos(const sitl_input& input)
{
    servo_packet pkt;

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
