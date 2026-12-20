// SPDX-License-Identifier: MIT
#pragma once

#include "common.hpp"
#include "iio_api.hpp"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

namespace iqnet
{

static constexpr double MAX_PHY_RATE = 61.44e6;  // AD9361, both directions together

const char *factor_name(const Direction dir);  // "decimation" or "interpolation"

// The context of libiio, one per URI and process: a USB device cannot be opened twice. The last
// user closes it.
class SharedContext
{
public:
    SharedContext() = default;
    ~SharedContext();
    SharedContext(const SharedContext &) = delete;
    SharedContext &operator=(const SharedContext &) = delete;

    void open(const IioApi &api, const std::string &uri);  // once; throws Error
    iio_context *get() const
    {
        return ctx.get();
    }

private:
    std::shared_ptr<iio_context> ctx;
};

/**
 * The AD9361 behind libiio: gain, frequency, bandwidth, and the sample rate together with the
 * factor of the filters in the PL. All methods may be called from any thread.
 *
 * Setters return 0 or a negative errno of libiio; what is impossible throws Error. Rates are
 * those on the host: the AD9361 runs at rate * factor.
 */
class Radio
{
public:
    /**
     * Only reads: another program may be using the radio.
     * @param uri of libiio, "" = its default context. Throws Error.
     */
    explicit Radio(const std::string &uri);
    ~Radio();
    Radio(const Radio &) = delete;
    Radio &operator=(const Radio &) = delete;

    // for what is not covered here: sensors and the IIO data path of the SoapySDR module
    iio_context *context() const
    {
        return ctx.get();
    }
    iio_device *port(const Direction dir) const  // FPGA data port
    {
        return ports[dir];
    }
    std::string address() const;  // of a network context, "" otherwise

    size_t channels(const Direction dir) const;

    std::string error_text(const int error) const;  // for the negative errno of a setter

    void set_defaults();                                     // the RF ports, and all AGC off
    int set_antenna(const Direction dir, const char *port);  // rf_port_select
    int select_port(const Direction dir);                    // the one the board has wired
    int set_frequency(const Direction dir, const double hz);
    int get_frequency(const Direction dir, double &hz) const;
    // Limited to what the AD9361 offers. 0 or less: the bandwidth follows the rate of this
    // direction from now on, until a number is set.
    int set_bandwidth(const Direction dir, const double hz);
    int get_bandwidth(const Direction dir, double &hz) const;
    void bandwidth_range(const Direction dir, double &min, double &max) const;
    // TX: 0 is the largest attenuation, 89 none
    int set_gain(const Direction dir, const size_t channel, const double db);
    int get_gain(const Direction dir, const size_t channel, double &db) const;
    int set_agc(const size_t channel, const int mode);  // IQNET_AGC_*
    int get_agc(const size_t channel, int &mode) const;
    int power_lo(const Direction dir, const bool on);
    bool lo_is_on(const Direction dir) const;  // false also if it cannot be read

    // Owned by the caller while it changes a factor or starts a stream, which fixes the factor
    typedef std::unique_lock<std::mutex> RateLock;
    RateLock lock_rates();

    int set_rate(const RateLock &, const Direction dir, const double rate);
    // Keeps the rate that was asked for if the AD9361 can do it with the new factor; if not,
    // warns: refusing would leave no order in which both can be changed.
    int set_factor(const RateLock &, const Direction dir, const unsigned factor);
    // the smallest factor up to max_factor that the rate is possible with
    int set_rate_auto(const RateLock &, const Direction dir, const double rate,
                      const unsigned max_factor);
    double rate(const Direction dir) const;  // the real one
    unsigned factor(const Direction dir) const
    {
        return factors[dir];
    }
    void rate_range(const Direction dir, double &min, double &max) const;
    double min_phy_rate() const;
    // only changes what error messages suggest
    void offer_factor(const Direction dir, const bool on)
    {
        factor_offered[dir] = on;
    }

private:
    iio_channel *phy_channel(const Direction dir, const size_t channel) const;
    std::string plan(const Direction dir, const double rate, const unsigned factor,
                     long long &phy_rate, bool &x8) const;
    int apply(const Direction dir, const double rate, const unsigned factor);
    void follow_rates();
    int write_bandwidth(const Direction dir, const double hz);

    const IioApi *api;
    SharedContext ctx;
    iio_device *phy = nullptr;
    iio_device *ports[2] = {nullptr, nullptr};
    mutable std::mutex attr_mutex[2];         // attributes of one direction
    bool auto_bandwidth[2] = {false, false};  // attr_mutex
    double min_bandwidth[2], max_bandwidth[2];

    std::mutex rate_mutex;
    std::atomic<unsigned> factors[2];
    bool factor_offered[2] = {false, false};
    double requested[2] = {0.0, 0.0};    // last rate asked for, 0 = none
    bool kernel_x8[2] = {false, false};  // the data port offers the x8 filters of old designs
    bool kernel_x8_used[2] = {false, false};
};

}  // namespace iqnet
