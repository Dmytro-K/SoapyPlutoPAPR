#include "SoapyPlutoSDR.hpp"
#include <cstring>
#include <sstream>
#include <stdexcept>

static Direction direction_of(const int direction)
{
    return direction == SOAPY_SDR_RX ? DIR_RX : DIR_TX;
}

static void IQNET_CALL log_to_soapy(const int level, const char *text, void *)
{
    SoapySDR_log(SoapySDRLogLevel(level), text);
}

SoapyPlutoSDR::SoapyPlutoSDR(const SoapySDR::Kwargs &args)
{
    set_log(IQNET_LOG_DEBUG, log_to_soapy, nullptr);

    if (args.count("label") != 0)
        SoapySDR_logf(SOAPY_SDR_INFO, "Opening %s...", args.at("label").c_str());

    std::string uri;
    if (args.count("uri") != 0)
    {
        uri = args.at("uri");
        SoapySDR_logf(SOAPY_SDR_INFO, "Using URI %s", uri.c_str());
    }
    else if (args.count("hostname") != 0)
    {
        uri = "ip:" + args.at("hostname");
    }
    radio.reset(new Radio(uri));
    radio->set_defaults();

    const std::string format =
        args.count("tezuka_format") != 0 ? args.at("tezuka_format") : "CS16";
    if (format.compare(0, 3, "CS8") == 0)
        wire_format = WireFormat::WIRE_CS8;
    else if (format.compare(0, 4, "CS12") == 0)
        wire_format = WireFormat::WIRE_CS12;
    else if (format.compare(0, 3, "AD8") == 0)
        wire_format = WireFormat::WIRE_AD8;
    else if (format.compare(0, 3, "AD6") == 0)
        wire_format = WireFormat::WIRE_AD6;

    parse_iqnet_args(args);
    radio->offer_factor(DIR_RX, factor_settable(SOAPY_SDR_RX));
    radio->offer_factor(DIR_TX, factor_settable(SOAPY_SDR_TX));
    parse_rate_args(args);
}

// upper bound for tezuka_udp_block_size (one IIO DMA block)
static constexpr unsigned long IQNET_MAX_BLOCK_SIZE = 16ul << 20;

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
    if (wire_adlns(wire_format) && !net.pl)
        throw std::runtime_error("tezuka_format=" + args.at("tezuka_format") +
                                 " needs tezuka_transport=udp and tezuka_udp_path=pl");

    if (!net.enabled && !net.tx_enabled)
        return;

    if (args.count("tezuka_udp_host") != 0)
        net.host = args.at("tezuka_udp_host");
    if (net.host.empty() && args.count("uri") != 0)
        net.host = host_from_uri(args.at("uri"));
    if (net.host.empty() && args.count("hostname") != 0)
        net.host = args.at("hostname");
    if (net.host.empty())
        net.host = radio->address();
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
        const char *key = factor_name(direction_of(direction));
        if (args.count(key) != 0)
            this->writeSetting(direction, 0, key, args.at(key));
    }
}

SoapyPlutoSDR::~SoapyPlutoSDR(void)
{
    // the streams use the context
    close_streams(SOAPY_SDR_RX);
    close_streams(SOAPY_SDR_TX);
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

    iio_context_get_version(radio->context(), &major, &minor, git_tag);
    char backend_ver[100];
    snprintf(backend_ver, 100, "%u.%u (git tag: %s)", major, minor, git_tag);
    info["backend_version"] = backend_ver;

    unsigned int nb_ctx_attrs = iio_context_get_attrs_count(radio->context());
    for (unsigned int i = 0; i < nb_ctx_attrs; i++)
    {
        const char *key, *value;
        iio_context_get_attr(radio->context(), i, &key, &value);
        info[key] = value;
    }

    return info;
}

/*******************************************************************
 * Channels API
 ******************************************************************/

size_t SoapyPlutoSDR::getNumChannels(const int dir) const
{
    return radio->channels(direction_of(dir));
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

        iio_device *dev = iio_context_find_device(radio->context(), deviceStr.c_str());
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

        iio_device *dev = iio_context_find_device(radio->context(), deviceStr.c_str());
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

const Caps &SoapyPlutoSDR::board_caps()
{
    std::lock_guard<std::mutex> lock(caps_mutex);
    if (!caps_known)
    {
        std::string err;
        if (!query_caps(net, caps, err))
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
    const std::string key = factor_name(direction_of(direction));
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
    info.key = factor_name(direction_of(direction));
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
    if (key != factor_name(direction_of(direction)))
    {
        if (key == "decimation" || key == "interpolation")
            throw std::runtime_error(key + " is not a setting of this direction, use " +
                                     factor_name(direction_of(direction)));
        SoapySDR_logf(SOAPY_SDR_WARNING, "unknown setting %s ignored", key.c_str());
        return;
    }
    unsigned factor = 0;
    for (const unsigned f : {1u, 2u, 4u, 8u})
        if (value == std::to_string(f))
            factor = f;
    if (factor == 0)
        throw std::runtime_error("invalid " + key + "=" + value + " (1, 2, 4 or 8)");

    const Radio::RateLock lock = radio->lock_rates();
    if (factor == radio->factor(direction_of(direction)))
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

    radio->set_factor(lock, direction_of(direction), factor);
}

std::string SoapyPlutoSDR::readSetting(const int direction, const size_t channel,
                                       const std::string &key) const
{
    return key == factor_name(direction_of(direction))
               ? std::to_string(radio->factor(direction_of(direction)))
               : "";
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
    radio->set_antenna(direction_of(direction), name.c_str());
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
        radio->set_agc(channel, automatic ? IQNET_AGC_SLOW : IQNET_AGC_OFF);
}

bool SoapyPlutoSDR::getGainMode(const int direction, const size_t channel) const
{
    int mode = IQNET_AGC_OFF;
    return direction == SOAPY_SDR_RX && radio->get_agc(channel, mode) == 0 &&
           mode != IQNET_AGC_OFF;
}

void SoapyPlutoSDR::setGain(const int direction, const size_t channel, const double value)
{
    radio->set_gain(direction_of(direction), channel, value);
}

void SoapyPlutoSDR::setGain(const int direction, const size_t channel, const std::string &name,
                            const double value)
{
    this->setGain(direction, channel, value);
}

double SoapyPlutoSDR::getGain(const int direction, const size_t channel,
                              const std::string &name) const
{
    double gain = 0.0;
    radio->get_gain(direction_of(direction), channel, gain);
    return gain;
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
    radio->set_frequency(direction_of(direction), frequency);
}

double SoapyPlutoSDR::getFrequency(const int direction, const size_t channel,
                                   const std::string &name) const
{
    double hz = 0.0;
    radio->get_frequency(direction_of(direction), hz);
    return hz;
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
void SoapyPlutoSDR::setSampleRate(const int direction, const size_t channel, const double rate)
{
    const Radio::RateLock lock = radio->lock_rates();
    radio->set_rate(lock, direction_of(direction), rate);

    if (direction == SOAPY_SDR_RX)
    {
        std::shared_ptr<rx_streamer> stream;
        {
            std::lock_guard<std::mutex> streams(stream_mutex);
            stream = rx_stream;
        }
        if (stream)
            stream->set_buffer_size_by_samplerate(size_t(rate));
    }
}

double SoapyPlutoSDR::getSampleRate(const int direction, const size_t channel) const
{
    return radio->rate(direction_of(direction));
}

std::vector<double> SoapyPlutoSDR::listSampleRates(const int direction, const size_t channel) const
{
    std::vector<double> options;
    const double factor = radio->factor(direction_of(direction));

    for (int i = 1; i <= 61; i++)
        if (i * 1e6 >= radio->min_phy_rate())
            options.push_back(i * 1e6 / factor);
    options.push_back(MAX_PHY_RATE / factor);
    return (options);
}

SoapySDR::RangeList SoapyPlutoSDR::getSampleRateRange(const int direction,
                                                      const size_t channel) const
{
    double min = 0.0, max = 0.0;
    radio->rate_range(direction_of(direction), min, max);
    return SoapySDR::RangeList(1, SoapySDR::Range(min, max));
}

void SoapyPlutoSDR::setBandwidth(const int direction, const size_t channel, const double bw)
{
    radio->set_bandwidth(direction_of(direction), bw);  // 0 = automatic
}

double SoapyPlutoSDR::getBandwidth(const int direction, const size_t channel) const
{
    double bw = 0.0;
    radio->get_bandwidth(direction_of(direction), bw);
    return bw;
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
