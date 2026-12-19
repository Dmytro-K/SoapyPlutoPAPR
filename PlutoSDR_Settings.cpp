#include "SoapyPlutoSDR.hpp"
#include "iqnet_proto.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>
#include <stdexcept>
#ifdef HAS_AD9361_IIO
#include <ad9361.h>
#endif

// One context for every open device of the process (a USB device cannot be opened twice):
// the last one closes it.
static iio_context *ctx = nullptr;
static unsigned ctx_users = 0;
static std::mutex ctx_mutex;

static void release_context()
{
    std::lock_guard<std::mutex> lock(ctx_mutex);
    if (--ctx_users == 0)
    {
        iio_context_destroy(ctx);
        ctx = nullptr;
    }
}

static constexpr double MAX_PHY_RATE = 61.44e6;  // AD9361, both directions together

// Does the FPGA data port offer the x8 decimation/interpolation of the ADI/Tezuka designs?
// Its kernel driver reads sampling_frequency_available as an error if it does not.
static bool has_kernel_x8(const iio_device *port, const bool output)
{
    const iio_channel *chn = iio_device_find_channel(port, "voltage0", output);
    char buf[128];
    return chn != nullptr && iio_channel_find_attr(chn, "sampling_frequency_available") &&
           iio_channel_attr_read(chn, "sampling_frequency_available", buf, sizeof(buf)) > 0;
}

SoapyPlutoSDR::SoapyPlutoSDR(const SoapySDR::Kwargs &args)
    : dev(nullptr), rx_dev(nullptr), tx_dev(nullptr)
{
    pl_factor[SOAPY_SDR_RX] = 1;
    pl_factor[SOAPY_SDR_TX] = 1;

    if (args.count("label") != 0)
        SoapySDR_logf(SOAPY_SDR_INFO, "Opening %s...", args.at("label").c_str());
    std::unique_lock<std::mutex> ctx_lock(ctx_mutex);
    if (ctx == nullptr)
    {
        if (args.count("uri") != 0)
        {

            ctx = iio_create_context_from_uri(args.at("uri").c_str());
            SoapySDR_logf(SOAPY_SDR_INFO, "Using URI %s", args.at("uri").c_str());
        }
        else if (args.count("hostname") != 0)
        {
            ctx = iio_create_network_context(args.at("hostname").c_str());
        }
        else
        {
            ctx = iio_create_default_context();
        }
    }

    if (ctx == nullptr)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "no device context found.");
        throw std::runtime_error("no device context found");
    }
    ctx_users++;
    ctx_lock.unlock();

    dev = iio_context_find_device(ctx, "ad9361-phy");
    rx_dev = iio_context_find_device(ctx, "cf-ad9361-lpc");
    tx_dev = iio_context_find_device(ctx, "cf-ad9361-dds-core-lpc");

    if (dev == nullptr || rx_dev == nullptr || tx_dev == nullptr)
    {
        release_context();
        SoapySDR_logf(SOAPY_SDR_ERROR, "no device found in this context.");
        throw std::runtime_error("no device found in this context");
    }

    this->setAntenna(SOAPY_SDR_RX, 0, "A_BALANCED");
    for (size_t chan = 0; chan < getNumChannels(SOAPY_SDR_RX); chan++)
        this->setGainMode(SOAPY_SDR_RX, chan, false);
    this->setAntenna(SOAPY_SDR_TX, 0, "A");

    const std::string format =
        args.count("tezuka_format") != 0 ? args.at("tezuka_format") : "CS16";
    if (format.compare(0, 3, "CS8") == 0)
        wire_format = WireFormat::WIRE_CS8;
    else if (format.compare(0, 4, "CS12") == 0)
        wire_format = WireFormat::WIRE_CS12;

    kernel_x8[SOAPY_SDR_RX] = has_kernel_x8(rx_dev, false);
    kernel_x8[SOAPY_SDR_TX] = has_kernel_x8(tx_dev, true);

    try
    {
        parse_iqnet_args(args);
        parse_rate_args(args);
    }
    catch (...)
    {
        release_context();
        throw;
    }
}

// Board address for the iqnet control/data connection: the host part of an
// "ip:<host>[:<port>]" URI, the hostname arg, or the address libiio resolved.
static std::string iqnet_host_from_uri(const std::string &uri)
{
    if (uri.compare(0, 3, "ip:") != 0)
        return "";
    std::string host = uri.substr(3);
    if (!host.empty() && host[0] == '[')
    {
        const size_t end = host.find(']');
        return end == std::string::npos ? "" : host.substr(1, end - 1);
    }
    const size_t colon = host.find(':');
    if (colon != std::string::npos && host.find(':', colon + 1) == std::string::npos)
        host.resize(colon);  // strip ":port" (more than one ':' = bare IPv6 literal)
    return host;
}

// upper bound for tezuka_udp_block_size (one IIO DMA block)
static constexpr unsigned long IQNET_MAX_BLOCK_SIZE = 16ul << 20;

static const char *factor_key(const int direction)
{
    return direction == SOAPY_SDR_RX ? "decimation" : "interpolation";
}

static unsigned long iqnet_arg_ulong(const SoapySDR::Kwargs &args, const char *key,
                                     const unsigned long min, const unsigned long max)
{
    const std::string &value = args.at(key);
    unsigned long v = 0;
    size_t used = 0;
    try
    {
        v = std::stoul(value, &used, 0);
    }
    catch (const std::exception &)
    {
        used = 0;
    }
    if (used == 0 || used != value.size() || v < min || v > max)
        throw std::runtime_error(std::string("invalid ") + key + "=" + value);
    return v;
}

void SoapyPlutoSDR::parse_iqnet_args(const SoapySDR::Kwargs &args)
{
    net = IqNetConfig();

    const std::string transport =
        args.count("tezuka_transport") != 0 ? args.at("tezuka_transport") : "iio";
    if (transport != "iio" && transport != "udp")
        throw std::runtime_error("invalid tezuka_transport=" + transport + " (iio or udp)");
    net.enabled = transport == "udp";

    const std::string path =
        args.count("tezuka_udp_path") != 0 ? args.at("tezuka_udp_path") : "kernel";
    if (path != "kernel" && path != "pl")
        throw std::runtime_error("invalid tezuka_udp_path=" + path + " (kernel or pl)");
    net.pl = net.enabled && path == "pl";

    const std::string tx_transport = args.count("tezuka_tx_transport") != 0
                                         ? args.at("tezuka_tx_transport")
                                     : net.pl ? "udp"
                                              : "iio";
    if (tx_transport != "iio" && tx_transport != "udp")
        throw std::runtime_error("invalid tezuka_tx_transport=" + tx_transport + " (iio or udp)");
    net.tx_enabled = tx_transport == "udp";

    if (!net.enabled && !net.tx_enabled)
        return;

    if (args.count("tezuka_udp_host") != 0)
        net.host = args.at("tezuka_udp_host");
    if (net.host.empty() && args.count("uri") != 0)
        net.host = iqnet_host_from_uri(args.at("uri"));
    if (net.host.empty() && args.count("hostname") != 0)
        net.host = args.at("hostname");
    if (net.host.empty())
    {
        const char *ip = iio_context_get_attr_value(ctx, "ip,ip-addr");
        if (ip != nullptr)
            net.host = ip;
    }
    if (net.host.empty())
        throw std::runtime_error("the UDP transport needs a network device: use uri=ip:<host>, "
                                 "hostname=<host> or tezuka_udp_host=<host>");

    if (args.count("tezuka_udp_port") != 0)
        net.udp_port = uint16_t(iqnet_arg_ulong(args, "tezuka_udp_port", 1, 65535));
    if (args.count("tezuka_udp_ctrl_port") != 0)
        net.ctrl_port = uint16_t(iqnet_arg_ulong(args, "tezuka_udp_ctrl_port", 1, 65535));
    if (args.count("tezuka_udp_rcvbuf") != 0)
        net.rcvbuf = iqnet_arg_ulong(args, "tezuka_udp_rcvbuf", 65536, 1ul << 30);
    if (args.count("tezuka_tx_start_level") != 0)
        net.tx_start_level = iqnet_arg_ulong(args, "tezuka_tx_start_level", 1, 0xFFFFFFFFul);

    // payload: whole CS12 bursts; path=kernel is limited to MTU 1500, the PL allows jumbo
    const bool kernel_rx = net.enabled && !net.pl;
    const unsigned long max_payload = kernel_rx ? IQNET_STD_PAYLOAD : IQNET_MAX_PAYLOAD;
    if (args.count("tezuka_udp_payload") != 0)
    {
        const unsigned long v =
            iqnet_arg_ulong(args, "tezuka_udp_payload", IQNET_BURST, 0xFFFFFFFFul);
        if (v % IQNET_BURST != 0 || v > max_payload)
            throw std::runtime_error(
                "invalid tezuka_udp_payload=" + args.at("tezuka_udp_payload") +
                ": must be a multiple of " + std::to_string(IQNET_BURST) + " between " +
                std::to_string(IQNET_BURST) + " and " + std::to_string(max_payload) +
                (kernel_rx ? " for tezuka_udp_path=kernel" : ""));
        net.payload = v;
    }
    const unsigned long payload = net.payload != 0 ? net.payload : IQNET_DEFAULT_PAYLOAD;

    // optional START parameters, passed through to the board (it validates them too)
    static const struct
    {
        const char *arg, *key;
        unsigned long min, max;
    } start_keys[] = {{"tezuka_udp_blocks", "blocks", 1, IQNET_MAX_BLOCKS},
                      {"tezuka_udp_block_size", "block_size", 0, 0xFFFFFFFFul},
                      {"tezuka_udp_gso", "gso", 0, IQNET_MAX_GSO}};
    for (const auto &k : start_keys)
    {
        if (args.count(k.arg) == 0)
            continue;
        // IIO DMA block settings of iqnet.ko: the board answers ERR to them with path=pl,
        // so fail here, at open time, instead of on activateStream()
        if (net.pl)
            throw std::runtime_error(std::string(k.arg) +
                                     " applies to tezuka_udp_path=kernel only, not to "
                                     "tezuka_udp_path=pl");
        const unsigned long v = iqnet_arg_ulong(args, k.arg, k.min, k.max);
        // the block must hold whole datagrams and stay within what the board can allocate
        if (std::string(k.arg) == "tezuka_udp_block_size" &&
            (v == 0 || v % payload != 0 || v > IQNET_MAX_BLOCK_SIZE))
            throw std::runtime_error("invalid tezuka_udp_block_size=" + args.at(k.arg) +
                                     ": must be a non-zero multiple of the payload (" +
                                     std::to_string(payload) + " bytes) and at most " +
                                     std::to_string(IQNET_MAX_BLOCK_SIZE) + " (16 MiB)");
        net.start_options += std::string(" ") + k.key + "=" + std::to_string(v);
    }

    if (net.enabled)
        SoapySDR_logf(SOAPY_SDR_INFO,
                      "RX transport: UDP from %s, local port %u, path=%s payload=%lu%s",
                      net.host.c_str(), (unsigned)net.udp_port, path.c_str(), payload,
                      net.start_options.c_str());
    if (net.tx_enabled)
        SoapySDR_logf(SOAPY_SDR_INFO, "TX transport: UDP to the PL of %s, payload=%lu",
                      net.host.c_str(), payload);
}

// device args decimation= and interpolation=, the same as the settings of these names
void SoapyPlutoSDR::parse_rate_args(const SoapySDR::Kwargs &args)
{
    for (const int direction : {SOAPY_SDR_RX, SOAPY_SDR_TX})
    {
        const char *key = factor_key(direction);
        if (args.count(key) != 0)
            this->writeSetting(direction, 0, key, args.at(key));
    }
}

SoapyPlutoSDR::~SoapyPlutoSDR(void)
{
    // the streams use the context
    close_streams(SOAPY_SDR_RX);
    close_streams(SOAPY_SDR_TX);

    long long samplerate = 0;
    if (kernel_x8_used[SOAPY_SDR_RX])
    {
        iio_channel_attr_read_longlong(iio_device_find_channel(dev, "voltage0", false),
                                       "sampling_frequency", &samplerate);
        iio_channel_attr_write_longlong(iio_device_find_channel(rx_dev, "voltage0", false),
                                        "sampling_frequency", samplerate);
    }

    if (kernel_x8_used[SOAPY_SDR_TX])
    {
        iio_channel_attr_read_longlong(iio_device_find_channel(dev, "voltage0", true),
                                       "sampling_frequency", &samplerate);
        iio_channel_attr_write_longlong(iio_device_find_channel(tx_dev, "voltage0", true),
                                        "sampling_frequency", samplerate);
    }

    release_context();
}

/*******************************************************************
 * Identification API
 ******************************************************************/

std::string SoapyPlutoSDR::getDriverKey(void) const
{
    return "PlutoSDR";
}

std::string SoapyPlutoSDR::getHardwareKey(void) const
{
    return "ADALM-PLUTO";
}

SoapySDR::Kwargs SoapyPlutoSDR::getHardwareInfo(void) const
{
    SoapySDR::Kwargs info;

    unsigned int major, minor;
    char git_tag[8];
    iio_library_get_version(&major, &minor, git_tag);
    char lib_ver[100];
    snprintf(lib_ver, 100, "%u.%u (git tag: %s)", major, minor, git_tag);
    info["library_version"] = lib_ver;

    iio_context_get_version(ctx, &major, &minor, git_tag);
    char backend_ver[100];
    snprintf(backend_ver, 100, "%u.%u (git tag: %s)", major, minor, git_tag);
    info["backend_version"] = backend_ver;

    unsigned int nb_ctx_attrs = iio_context_get_attrs_count(ctx);
    for (unsigned int i = 0; i < nb_ctx_attrs; i++)
    {
        const char *key, *value;
        iio_context_get_attr(ctx, i, &key, &value);
        info[key] = value;
    }

    return info;
}

/*******************************************************************
 * Channels API
 ******************************************************************/

size_t SoapyPlutoSDR::getNumChannels(const int dir) const
{
    // the FPGA data port has an I and a Q channel per RF channel; an AD9361 in 1R1T mode (or
    // an AD9363/AD9364) shows only the first pair
    const bool tx = dir == SOAPY_SDR_TX;
    return iio_device_find_channel(tx ? tx_dev : rx_dev, "voltage2", tx) != nullptr ? 2 : 1;
}

bool SoapyPlutoSDR::getFullDuplex(const int direction, const size_t channel) const
{
    return (true);
}

/*******************************************************************
 * Sensor API
 ******************************************************************/

bool SoapyPlutoSDR::is_sensor_channel(struct iio_channel *chn) const
{
    return (!iio_channel_is_output(chn) &&
            (iio_channel_find_attr(chn, "raw") || iio_channel_find_attr(chn, "input")));
}

double SoapyPlutoSDR::double_from_buf(const char *buf) const
{
    std::istringstream val_as_string(buf);
    val_as_string.imbue(std::locale::classic());  // ignore global C++ locale

    double val = 0.0;
    val_as_string >> val;

    return val;
}

double SoapyPlutoSDR::get_sensor_value(struct iio_channel *chn) const
{
    char buf[32];
    double val = 0.0;

    if (iio_channel_find_attr(chn, "input"))
    {
        if (iio_channel_attr_read(chn, "input", buf, sizeof(buf)) > 0)
        {
            val = double_from_buf(buf);
        }
    }
    else
    {
        if (iio_channel_attr_read(chn, "raw", buf, sizeof(buf)) > 0)
        {
            val = double_from_buf(buf);
        }

        if (iio_channel_find_attr(chn, "offset"))
        {
            if (iio_channel_attr_read(chn, "offset", buf, sizeof(buf)) > 0)
            {
                val += double_from_buf(buf);
            }
        }

        if (iio_channel_find_attr(chn, "scale"))
        {
            if (iio_channel_attr_read(chn, "scale", buf, sizeof(buf)) > 0)
            {
                val *= double_from_buf(buf);
            }
        }
    }

    return val / 1000.0;
}

std::string SoapyPlutoSDR::id_to_unit(const std::string &id) const
{
    static std::map<std::string, std::string> id_to_unit_table = {
        {"current", "A"},
        {"power", "W"},
        {"temp", "C"},
        {"voltage", "V"},
    };

    for (auto it_match : id_to_unit_table)
    {

        // if the id starts with a known prefix, retreive its unit.
        if (id.substr(0, it_match.first.size()) == it_match.first)
        {
            return it_match.second;
        }
    }
    return std::string();
}

std::vector<std::string> SoapyPlutoSDR::listSensors(void) const
{
    /*
    iio:device2: xadc
        10 channels found:
            temp0:  (input)
            voltage0: vccint (input)
            voltage1: vccaux (input)
            voltage2: vccbram (input)
            voltage3: vccpint (input)
            voltage4: vccpaux (input)
            voltage5: vccoddr (input)
            voltage6: vrefp (input)
            voltage7: vrefn (input)
            voltage8:  (input)
    iio:device0: adm1177
        2 channels found:
            current0:  (input)
            voltage0:  (input)
    iio:device1: ad9361-phy
        9 channels found:
            temp0:  (input)
            voltage2:  (input)
    */
    std::vector<std::string> sensors;

    sensors.push_back("xadc_temp0");
    sensors.push_back("xadc_voltage0");
    sensors.push_back("xadc_voltage1");
    sensors.push_back("xadc_voltage2");
    sensors.push_back("xadc_voltage3");
    sensors.push_back("xadc_voltage4");
    sensors.push_back("xadc_voltage5");
    sensors.push_back("xadc_voltage6");
    sensors.push_back("xadc_voltage7");
    sensors.push_back("xadc_voltage8");
    sensors.push_back("adm1177_current0");
    sensors.push_back("adm1177_voltage0");
    sensors.push_back("ad9361-phy_temp0");
    sensors.push_back("ad9361-phy_voltage2");

    return sensors;
}

SoapySDR::ArgInfo SoapyPlutoSDR::getSensorInfo(const std::string &key) const
{
    SoapySDR::ArgInfo info;

    std::size_t dash = key.find("_");
    if (dash < std::string::npos)
    {
        std::string deviceStr = key.substr(0, dash);
        std::string channelStr = key.substr(dash + 1);

        iio_device *dev = iio_context_find_device(ctx, deviceStr.c_str());
        if (!dev)
            return info;
        iio_channel *chn = iio_device_find_channel(dev, channelStr.c_str(), false);
        if (!chn)
            return info;

        const char *name = iio_channel_get_name(chn);
        info.key = key;
        if (name)
            info.name = name;
        info.type = SoapySDR::ArgInfo::FLOAT;
        info.value = "0.0";
        info.units = id_to_unit(channelStr);
    }

    return info;
}

std::string SoapyPlutoSDR::readSensor(const std::string &key) const
{
    std::string sensorValue;

    std::size_t dash = key.find("_");
    if (dash < std::string::npos)
    {
        std::string deviceStr = key.substr(0, dash);
        std::string channelStr = key.substr(dash + 1);

        iio_device *dev = iio_context_find_device(ctx, deviceStr.c_str());
        if (!dev)
            return sensorValue;
        iio_channel *chn = iio_device_find_channel(dev, channelStr.c_str(), false);
        if (!chn)
            return sensorValue;

        double value = get_sensor_value(chn);
        sensorValue.assign(std::to_string(value));
    }

    return sensorValue;
}

/*******************************************************************
 * Settings API
 ******************************************************************/

SoapySDR::ArgInfoList SoapyPlutoSDR::getSettingInfo(void) const
{
    SoapySDR::ArgInfoList setArgs;

    return setArgs;
}

void SoapyPlutoSDR::writeSetting(const std::string &key, const std::string &value)
{
}

std::string SoapyPlutoSDR::readSetting(const std::string &key) const
{
    std::string info;

    return info;
}

// Only where the PL filters can be used; elsewhere the setting would have no effect.
bool SoapyPlutoSDR::factor_settable(const int direction) const
{
    return direction == SOAPY_SDR_RX ? net.pl : net.tx_enabled;
}

const iqnet::Caps &SoapyPlutoSDR::board_caps()
{
    std::lock_guard<std::mutex> lock(caps_mutex);
    if (!caps_known)
    {
        std::string err;
        if (!iqnet::query_caps(net, caps, err))
            throw std::runtime_error("iqnet: " + err);  // ask again next time
        caps_known = true;
        SoapySDR_logf(SOAPY_SDR_DEBUG, "iqnet board: pl=%d tx=%d decim=%u interp=%u channels=%u",
                      (int)caps.pl, (int)caps.tx, caps.decim, caps.interp, caps.channels);
    }
    return caps;
}

// throws if the factor cannot be used with this device
void SoapyPlutoSDR::check_factor(const int direction, const unsigned factor)
{
    const std::string key = factor_key(direction);
    if (factor == 1)
        return;
    if (!factor_settable(direction))
        throw std::runtime_error(key + " runs in the PL and needs " +
                                 (direction == SOAPY_SDR_RX
                                      ? "tezuka_transport=udp,tezuka_udp_path=pl"
                                      : "tezuka_tx_transport=udp"));
    const unsigned max = direction == SOAPY_SDR_RX ? board_caps().decim : board_caps().interp;
    if (factor > max)
        throw std::runtime_error(max <= 1
                                     ? "the board firmware has no " + key + " in the PL"
                                     : key + " of the board is limited to " + std::to_string(max));
}

SoapySDR::ArgInfoList SoapyPlutoSDR::getSettingInfo(const int direction,
                                                    const size_t channel) const
{
    SoapySDR::ArgInfoList setArgs;
    if (!factor_settable(direction))
        return setArgs;

    SoapySDR::ArgInfo info;
    info.key = factor_key(direction);
    info.value = "1";
    info.name = direction == SOAPY_SDR_RX ? "Decimation" : "Interpolation";
    info.description = "Factor of the filters in the FPGA. The AD9361 runs at the sample rate "
                       "times this factor. Cannot be changed while the stream is active.";
    info.type = SoapySDR::ArgInfo::INT;
    info.options = {"1", "2", "4", "8"};
    info.optionNames = {"off", "x2", "x4", "x8"};
    setArgs.push_back(info);
    return setArgs;
}

void SoapyPlutoSDR::writeSetting(const int direction, const size_t channel, const std::string &key,
                                 const std::string &value)
{
    if (key != factor_key(direction))
    {
        if (key == "decimation" || key == "interpolation")
            throw std::runtime_error(key + " is not a setting of this direction, use " +
                                     factor_key(direction));
        SoapySDR_logf(SOAPY_SDR_WARNING, "unknown setting %s ignored", key.c_str());
        return;
    }
    unsigned factor = 0;
    for (const unsigned f : {1u, 2u, 4u, 8u})
        if (value == std::to_string(f))
            factor = f;
    if (factor == 0)
        throw std::runtime_error("invalid " + key + "=" + value + " (1, 2, 4 or 8)");

    std::lock_guard<std::mutex> lock(rate_mutex);
    if (factor == pl_factor[direction])
        return;

    bool active = false;
    {
        std::lock_guard<std::mutex> streams(stream_mutex);
        active = direction == SOAPY_SDR_RX ? rx_stream && rx_stream->is_active()
                                           : tx_stream && tx_stream->is_active();
    }
    if (active)
        throw std::runtime_error(key + " cannot be changed while the stream is active");
    check_factor(direction, factor);

    // Keep the host sample rate the caller asked for. If the AD9361 cannot run at what that
    // needs, a setSampleRate() has to follow: refusing the factor would leave no order in which
    // both can be changed.
    if (requested_rate[direction] > 0.0)
    {
        long long phy_rate = 0;
        bool x8 = false;
        if (plan_sample_rate(direction, requested_rate[direction], factor, phy_rate, x8).empty())
        {
            apply_sample_rate(direction, requested_rate[direction], factor);
        }
        else
        {
            SoapySDR_logf(SOAPY_SDR_WARNING,
                          "%g MSPS is not possible with %s=%u: the sample rate is %g MSPS until "
                          "setSampleRate() is called",
                          requested_rate[direction] / 1e6, key.c_str(), factor,
                          getSampleRate(direction, channel) * pl_factor[direction] / factor / 1e6);
            requested_rate[direction] = 0.0;
        }
    }
    pl_factor[direction] = factor;
}

std::string SoapyPlutoSDR::readSetting(const int direction, const size_t channel,
                                       const std::string &key) const
{
    return key == factor_key(direction) ? std::to_string(pl_factor[direction].load()) : "";
}

/*******************************************************************
 * Antenna API
 ******************************************************************/

std::vector<std::string> SoapyPlutoSDR::listAntennas(const int direction,
                                                     const size_t channel) const
{
    std::vector<std::string> options;
    if (direction == SOAPY_SDR_RX)
        options.push_back("A_BALANCED");
    if (direction == SOAPY_SDR_TX)
        options.push_back("A");
    return (options);
}

void SoapyPlutoSDR::setAntenna(const int direction, const size_t channel, const std::string &name)
{
    if (direction == SOAPY_SDR_RX)
    {
        std::lock_guard<std::mutex> lock(rx_device_mutex);
        iio_channel_attr_write(iio_device_find_channel(dev, "voltage0", false), "rf_port_select",
                               name.c_str());
    }

    else if (direction == SOAPY_SDR_TX)
    {
        std::lock_guard<std::mutex> lock(tx_device_mutex);
        iio_channel_attr_write(iio_device_find_channel(dev, "voltage0", true), "rf_port_select",
                               name.c_str());
    }
}

std::string SoapyPlutoSDR::getAntenna(const int direction, const size_t channel) const
{
    std::string options;

    if (direction == SOAPY_SDR_RX)
    {
        options = "A_BALANCED";
    }
    else if (direction == SOAPY_SDR_TX)
    {

        options = "A";
    }
    return options;
}

/*******************************************************************
 * Frontend corrections API
 ******************************************************************/

bool SoapyPlutoSDR::hasDCOffsetMode(const int direction, const size_t channel) const
{
    return (false);
}

/*******************************************************************
 * Gain API
 ******************************************************************/

std::vector<std::string> SoapyPlutoSDR::listGains(const int direction, const size_t channel) const
{
    std::vector<std::string> options;
    options.push_back("PGA");
    return (options);
}

bool SoapyPlutoSDR::hasGainMode(const int direction, const size_t channel) const
{
    if (direction == SOAPY_SDR_RX)
        return true;
    return false;
}

void SoapyPlutoSDR::setGainMode(const int direction, const size_t channel, const bool automatic)
{
    if (direction == SOAPY_SDR_RX)
    {
        iio_channel *chn = phy_channel(direction, channel);
        std::lock_guard<std::mutex> lock(rx_device_mutex);
        gainMode[channel] = automatic;
        iio_channel_attr_write(chn, "gain_control_mode", automatic ? "slow_attack" : "manual");
    }
}

bool SoapyPlutoSDR::getGainMode(const int direction, const size_t channel) const
{
    return direction == SOAPY_SDR_RX && channel < MAX_CHANNELS && gainMode[channel];
}

// AD9361 channel with the gain of one RF channel
iio_channel *SoapyPlutoSDR::phy_channel(const int direction, const size_t channel) const
{
    const std::string name = "voltage" + std::to_string(channel);
    iio_channel *chn = channel < getNumChannels(direction)
                           ? iio_device_find_channel(dev, name.c_str(), direction == SOAPY_SDR_TX)
                           : nullptr;
    if (chn == nullptr)
        throw std::runtime_error("the device has no channel " + std::to_string(channel));
    return chn;
}

void SoapyPlutoSDR::setGain(const int direction, const size_t channel, const double value)
{
    long long gain = (long long)value;
    iio_channel *chn = phy_channel(direction, channel);
    if (direction == SOAPY_SDR_RX)
    {
        std::lock_guard<std::mutex> lock(rx_device_mutex);
        iio_channel_attr_write_longlong(chn, "hardwaregain", gain);
    }

    else if (direction == SOAPY_SDR_TX)
    {
        std::lock_guard<std::mutex> lock(tx_device_mutex);
        gain = gain - 89;
        iio_channel_attr_write_longlong(chn, "hardwaregain", gain);
    }
}

void SoapyPlutoSDR::setGain(const int direction, const size_t channel, const std::string &name,
                            const double value)
{
    this->setGain(direction, channel, value);
}

double SoapyPlutoSDR::getGain(const int direction, const size_t channel,
                              const std::string &name) const
{
    long long gain = 0;
    iio_channel *chn = phy_channel(direction, channel);

    if (direction == SOAPY_SDR_RX)
    {

        std::lock_guard<std::mutex> lock(rx_device_mutex);

        if (iio_channel_attr_read_longlong(chn, "hardwaregain", &gain) != 0)
            return 0;
    }

    else if (direction == SOAPY_SDR_TX)
    {

        std::lock_guard<std::mutex> lock(tx_device_mutex);

        if (iio_channel_attr_read_longlong(chn, "hardwaregain", &gain) != 0)
            return 0;
        gain = gain + 89;
    }
    return double(gain);
}

SoapySDR::Range SoapyPlutoSDR::getGainRange(const int direction, const size_t channel,
                                            const std::string &name) const
{
    if (direction == SOAPY_SDR_RX)
        return (SoapySDR::Range(0, 71));
    return (SoapySDR::Range(0, 89));
}

/*******************************************************************
 * Frequency API
 ******************************************************************/

void SoapyPlutoSDR::setFrequency(const int direction, const size_t channel,
                                 const std::string &name, const double frequency,
                                 const SoapySDR::Kwargs &args)
{
    long long freq = (long long)frequency;
    if (direction == SOAPY_SDR_RX)
    {

        std::lock_guard<std::mutex> lock(rx_device_mutex);
        iio_channel_attr_write_longlong(iio_device_find_channel(dev, "altvoltage0", true),
                                        "frequency", freq);
    }

    else if (direction == SOAPY_SDR_TX)
    {
        std::lock_guard<std::mutex> lock(tx_device_mutex);
        iio_channel_attr_write_longlong(iio_device_find_channel(dev, "altvoltage1", true),
                                        "frequency", freq);
    }
}

double SoapyPlutoSDR::getFrequency(const int direction, const size_t channel,
                                   const std::string &name) const
{
    long long freq = 0;

    if (direction == SOAPY_SDR_RX)
    {

        std::lock_guard<std::mutex> lock(rx_device_mutex);

        if (iio_channel_attr_read_longlong(iio_device_find_channel(dev, "altvoltage0", true),
                                           "frequency", &freq) != 0)
            return 0;
    }

    else if (direction == SOAPY_SDR_TX)
    {

        std::lock_guard<std::mutex> lock(tx_device_mutex);

        if (iio_channel_attr_read_longlong(iio_device_find_channel(dev, "altvoltage1", true),
                                           "frequency", &freq) != 0)
            return 0;
    }

    return double(freq);
}

SoapySDR::ArgInfoList SoapyPlutoSDR::getFrequencyArgsInfo(const int direction,
                                                          const size_t channel) const
{

    SoapySDR::ArgInfoList freqArgs;

    return freqArgs;
}

std::vector<std::string> SoapyPlutoSDR::listFrequencies(const int direction,
                                                        const size_t channel) const
{
    std::vector<std::string> names;
    names.push_back("RF");
    return (names);
}

SoapySDR::RangeList SoapyPlutoSDR::getFrequencyRange(const int direction, const size_t channel,
                                                     const std::string &name) const
{
    return (SoapySDR::RangeList(1, SoapySDR::Range(46000000, 6000000000ull)));
}

/*******************************************************************
 * Sample Rate API
 ******************************************************************/
// lowest rate the AD9361 itself can run at
double SoapyPlutoSDR::min_phy_rate() const
{
#ifdef HAS_AD9361_IIO
    return 25e6 / 48;  // ad9361_set_bb_rate() loads a x4 FIR if needed
#else
    return 25e6 / 12;
#endif
}

static std::string rate_order_hint(const int direction, const bool settable)
{
    return settable ? std::string("; to change both, set ") + factor_key(direction) +
                          " first, then the rate"
                    : "";
}

void SoapyPlutoSDR::setSampleRate(const int direction, const size_t channel, const double rate)
{
    std::lock_guard<std::mutex> lock(rate_mutex);
    apply_sample_rate(direction, rate, pl_factor[direction]);
    requested_rate[direction] = rate;
}

// The AD9361 rate for `rate` samples per second on the host, and whether the x8 filters of old
// designs are needed for it. Returns what is wrong with the rate, or an empty string.
std::string SoapyPlutoSDR::plan_sample_rate(const int direction, const double rate,
                                            const unsigned factor, long long &phy_rate,
                                            bool &x8) const
{
    const double wanted = rate * factor;
    const double min = min_phy_rate();

    if (!(wanted > 0.0) || std::round(wanted) > MAX_PHY_RATE)
    {
        std::ostringstream msg;
        msg << "sample rate " << rate / 1e6 << " MSPS with " << factor_key(direction) << "="
            << factor << " needs the AD9361 at " << wanted / 1e6 << " MSPS; it supports at most "
            << MAX_PHY_RATE / 1e6 << rate_order_hint(direction, factor_settable(direction));
        return msg.str();
    }

    // note that there are some gaps and rounding errors since we get truncated values from IIO
    // e.g. 25e6/12 = 2083333.333 is read as 2083333 but written as 2083334
    const double slack = 8.0;
    x8 = wanted < min - slack && factor == 1 && kernel_x8[direction];
    const double phy = x8 ? wanted * 8 : wanted;
    if (phy < min - slack)
    {
        std::ostringstream msg;
        msg << "sample rate " << rate / 1e6 << " MSPS with " << factor_key(direction) << "="
            << factor << " is too low: the AD9361 runs at " << min / 1e6 << " MSPS or more"
            << rate_order_hint(direction, factor_settable(direction));
        return msg.str();
    }
    phy_rate = (long long)std::max(std::round(phy), std::ceil(min));
    return "";
}

// Program the AD9361 for `rate` samples per second on the host. rate_mutex is held.
// Throws before changing anything if the AD9361 cannot run at the rate this needs.
void SoapyPlutoSDR::apply_sample_rate(const int direction, const double rate,
                                      const unsigned factor)
{
    const bool tx = direction == SOAPY_SDR_TX;
    long long samplerate = 0;
    bool x8 = false;
    const std::string error = plan_sample_rate(direction, rate, factor, samplerate, x8);
    if (!error.empty())
        throw std::runtime_error(error);

    iio_channel_attr_write_longlong(iio_device_find_channel(dev, "voltage0", tx),
                                    "sampling_frequency", samplerate);

#ifdef HAS_AD9361_IIO
    if (ad9361_set_bb_rate(dev, (unsigned long)samplerate))
        SoapySDR_logf(SOAPY_SDR_ERROR, "Unable to set BB rate.");
#endif

    // FPGA data port rate must be set AFTER ad9361_set_bb_rate() which
    // reconfigures the entire decimation chain and resets the FPGA rate.
    if (kernel_x8[direction])
        iio_channel_attr_write_longlong(
            iio_device_find_channel(tx ? tx_dev : rx_dev, "voltage0", tx), "sampling_frequency",
            x8 ? samplerate / 8 : samplerate);
    kernel_x8_used[direction] = x8;

    // the AD9361 has one rate for both directions
    const int other = tx ? SOAPY_SDR_RX : SOAPY_SDR_TX;
    if (requested_rate[other] > 0.0)
    {
        const double now = this->getSampleRate(other, 0);
        if (std::fabs(now - requested_rate[other]) > 1e-4 * requested_rate[other])
            SoapySDR_logf(SOAPY_SDR_WARNING,
                          "the AD9361 has one sample rate: this changed the %s rate to %g MSPS",
                          tx ? "RX" : "TX", now / 1e6);
    }

    if (!tx)
    {
        std::shared_ptr<rx_streamer> stream;
        {
            std::lock_guard<std::mutex> lock(stream_mutex);
            stream = rx_stream;
        }
        if (stream)
            stream->set_buffer_size_by_samplerate(size_t(rate));
    }
}

double SoapyPlutoSDR::getSampleRate(const int direction, const size_t channel) const
{
    // the rate of the data port includes the x8 filters, if the kernel offers them
    const bool tx = direction == SOAPY_SDR_TX;
    const iio_device *source = !kernel_x8[direction] ? dev : tx ? tx_dev : rx_dev;
    long long samplerate = 0;
    if (iio_channel_attr_read_longlong(iio_device_find_channel(source, "voltage0", tx),
                                       "sampling_frequency", &samplerate) != 0)
        return 0;

    return double(samplerate) / pl_factor[direction];
}

std::vector<double> SoapyPlutoSDR::listSampleRates(const int direction, const size_t channel) const
{
    std::vector<double> options;
    const double factor = pl_factor[direction];

    for (int i = 1; i <= 61; i++)
        if (i * 1e6 >= min_phy_rate())
            options.push_back(i * 1e6 / factor);
    options.push_back(MAX_PHY_RATE / factor);
    return (options);
}

SoapySDR::RangeList SoapyPlutoSDR::getSampleRateRange(const int direction,
                                                      const size_t channel) const
{
    const double factor = pl_factor[direction];
    const double min = min_phy_rate() / (factor == 1 && kernel_x8[direction] ? 8 : factor);
    return SoapySDR::RangeList(1, SoapySDR::Range(min, MAX_PHY_RATE / factor));
}

void SoapyPlutoSDR::setBandwidth(const int direction, const size_t channel, const double bw)
{
    long long bandwidth = (long long)bw;
    if (direction == SOAPY_SDR_RX)
    {
        std::lock_guard<std::mutex> lock(rx_device_mutex);
        iio_channel_attr_write_longlong(iio_device_find_channel(dev, "voltage0", false),
                                        "rf_bandwidth", bandwidth);
    }

    else if (direction == SOAPY_SDR_TX)
    {
        std::lock_guard<std::mutex> lock(tx_device_mutex);
        iio_channel_attr_write_longlong(iio_device_find_channel(dev, "voltage0", true),
                                        "rf_bandwidth", bandwidth);
    }
}

double SoapyPlutoSDR::getBandwidth(const int direction, const size_t channel) const
{
    long long bandwidth = 0;

    if (direction == SOAPY_SDR_RX)
    {
        std::lock_guard<std::mutex> lock(rx_device_mutex);

        if (iio_channel_attr_read_longlong(iio_device_find_channel(dev, "voltage0", false),
                                           "rf_bandwidth", &bandwidth) != 0)
            return 0;
    }

    else if (direction == SOAPY_SDR_TX)
    {
        std::lock_guard<std::mutex> lock(tx_device_mutex);

        if (iio_channel_attr_read_longlong(iio_device_find_channel(dev, "voltage0", true),
                                           "rf_bandwidth", &bandwidth) != 0)
            return 0;
    }

    return double(bandwidth);
}

std::vector<double> SoapyPlutoSDR::listBandwidths(const int direction, const size_t channel) const
{
    std::vector<double> options;
    // options.push_back(0.2e6);
    for (int i = 0; i < 56; i++)
        options.push_back(i * 1e6);
    /*
options.push_back(1e6);
options.push_back(2e6);
options.push_back(3e6);
options.push_back(4e6);
options.push_back(5e6);
options.push_back(6e6);
options.push_back(7e6);
options.push_back(8e6);
options.push_back(9e6);
options.push_back(10e6);
options.push_back(12e6);
options.push_back(15e6);
*/
    return (options);
}
