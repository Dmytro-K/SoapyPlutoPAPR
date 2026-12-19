#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Types.hpp>
#include <atomic>
#include <cstdint>
#include <iio.h>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "PlutoSDR_Convert.hpp"
#include "PlutoSDR_IqNet.hpp"

// CS12 sync bursts of the RX stream (pd_rx_frontend, formerly cs12_sync_frame.v)
static constexpr uint32_t CS12_BURSTS_PER_SYNC = 262144 / 8;  // must match SYNC_PERIOD_SAMPLES

// Channels of a stream: the wire always carries A before B, the caller's buffers follow the
// order given to setupStream().
struct StreamChannels
{
    // an empty list means channel 0; throws if the list is not a set of 0 and 1
    explicit StreamChannels(const std::vector<size_t> &channels);

    size_t count = 0;
    unsigned mask = 0;                      // bit 0 is channel A
    size_t channel[MAX_CHANNELS] = {0, 0};  // wire position -> device channel
    size_t buffer[MAX_CHANNELS] = {0, 0};   // wire position -> caller's buffer
};

// start(), stop() and recv() may be called from different threads at the same time
class rx_streamer
{
public:
    rx_streamer(const iio_device *dev, const plutosdrStreamFormat format,
                const WireFormat wire_format, const std::vector<size_t> &channels,
                const SoapySDR::Kwargs &args, const IqNetConfig &net = IqNetConfig());
    ~rx_streamer();

    // Give up the socket or the IIO buffer for good, so that the next stream can have them even
    // while a call in another thread still holds this object. All calls fail after it.
    void close();

    int recv(void *const *buffs, const size_t numElems, int &flags, long long &timeNs,
             const long timeoutUs = 100000);
    int start(const int flags, const long long timeNs, const size_t numElems);

    int stop(const int flags, const long long timeNs = 100000);

    void set_buffer_size_by_samplerate(const size_t _samplerate);

    // decimation in the PL, used by the next start() of the UDP transport
    void set_decimation(const unsigned decim);

    bool is_active() const
    {
        return active;
    }

    size_t get_mtu_size();

private:
    void set_buffer_size(const size_t _buffer_size, const size_t num_kernel);
    void set_mtu_size(const size_t mtu_size);
    void stop_locked();

    std::mutex control_mutex;  // start/stop/resize; taken before io_mutex
    std::mutex io_mutex;       // recv and everything it uses
    std::atomic<bool> interrupted{false};
    std::atomic<bool> active{false};
    bool closed = false;  // written with both mutexes held

    std::vector<iio_channel *> channel_list;
    const iio_device *dev;

    size_t buffer_size;
    size_t byte_offset = 0;
    size_t items_in_buffer = 0;
    iio_buffer *buf;
    const plutosdrStreamFormat format;
    const WireFormat wire_format;
    const StreamChannels chans;
    const size_t nch;
    const unsigned chan_mask;
    size_t mtu_size;

    // CS12 wire format
    int recv_cs12(void *const *buffs, const size_t numElems);
    void decode_cs12(const uint8_t *d, const size_t len);
    bool is_sync_burst(const uint8_t *b) const;
    void reset_cs12();
    void clear_iq();
    size_t output_iq(void *const *buffs, const size_t offset, const size_t numElems);

    // wire CS16/CS8 items -> host format at element `offset` of the caller's buffers
    void convert_direct(const uint8_t *src, void *const *buffs, const size_t offset,
                        const size_t items);

    // UDP transport (PlutoSDR_IqNet.cpp)
    struct UdpRx;
    struct UdpRxDeleter
    {
        void operator()(UdpRx *p) const;
    };
    std::unique_ptr<UdpRx, UdpRxDeleter> udp;
    void udp_open(const IqNetConfig &net);
    int udp_start();
    void udp_stop();
    void udp_close();
    void udp_interrupt();
    void udp_resume();
    int udp_recv(void *const *buffs, const size_t numElems, const long timeoutUs);
    int udp_fill(const long long waitUs);
    void udp_gap_cs12(const uint8_t *&data, size_t &len, const uint64_t lost, const bool restart);
    size_t udp_mtu() const;
    size_t udp_payload() const;

    std::vector<int16_t> iq[MAX_CHANNELS];  // decoded I,Q,I,Q... per channel, equal sizes
    size_t iq_pos = 0;                      // read position, in IQ pairs
    std::vector<uint8_t> carry;             // undecoded tail of the previous refill
    std::vector<uint8_t> work;              // carry + current refill
    bool synced = false;
    uint32_t bursts_since_sync = 0;
    uint32_t last_counter[MAX_CHANNELS] = {0, 0};
    bool overflow = false;
};

// The wire format of the IIO path is always CS16; over UDP it is the one of the device.
class tx_streamer
{

public:
    tx_streamer(const iio_device *dev, const plutosdrStreamFormat format,
                const WireFormat wire_format, const std::vector<size_t> &channels,
                const SoapySDR::Kwargs &args, const IqNetConfig &net = IqNetConfig());
    ~tx_streamer();
    void close();  // as rx_streamer::close(); does not wait for a burst to be played
    int start(const unsigned interp);
    int stop();
    int send(const void *const *buffs, const size_t numElems, int &flags, const long long timeNs,
             const long timeoutUs);
    int read_status(size_t &chanMask, int &flags, long long &timeNs, const long timeoutUs);
    size_t get_mtu_size();
    bool is_active() const;

private:
    int send_buf();
    void create_buffer(const size_t _buffer_size, const size_t num_kernel);

    std::mutex control_mutex;  // start against close; taken before io_mutex
    std::mutex io_mutex;       // the IIO buffer
    bool closed = false;       // control_mutex
    std::vector<iio_channel *> channel_list;
    const iio_device *dev;
    const plutosdrStreamFormat format;
    const StreamChannels chans;
    const size_t nch;

    iio_buffer *buf;
    size_t buffer_size = 0;
    size_t items_in_buffer = 0;
    std::atomic<bool> active{false};

    std::unique_ptr<iqnet::UdpTx> udp;
};

class SoapyPlutoSDR : public SoapySDR::Device
{

public:
    SoapyPlutoSDR(const SoapySDR::Kwargs &args);
    ~SoapyPlutoSDR();

    /*******************************************************************
     * Identification API
     ******************************************************************/

    std::string getDriverKey(void) const;

    std::string getHardwareKey(void) const;

    SoapySDR::Kwargs getHardwareInfo(void) const;

    /*******************************************************************
     * Channels API
     ******************************************************************/

    size_t getNumChannels(const int) const;

    bool getFullDuplex(const int direction, const size_t channel) const;

    /*******************************************************************
     * Stream API
     ******************************************************************/

    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const;

    std::string getNativeStreamFormat(const int direction, const size_t channel,
                                      double &fullScale) const;

    SoapySDR::ArgInfoList getStreamArgsInfo(const int direction, const size_t channel) const;

    SoapySDR::Stream *setupStream(const int direction, const std::string &format,
                                  const std::vector<size_t> &channels = std::vector<size_t>(),
                                  const SoapySDR::Kwargs &args = SoapySDR::Kwargs());

    void closeStream(SoapySDR::Stream *stream);

    size_t getStreamMTU(SoapySDR::Stream *stream) const;

    int activateStream(SoapySDR::Stream *stream, const int flags = 0, const long long timeNs = 0,
                       const size_t numElems = 0);

    int deactivateStream(SoapySDR::Stream *stream, const int flags = 0,
                         const long long timeNs = 0);

    int readStream(SoapySDR::Stream *stream, void *const *buffs, const size_t numElems, int &flags,
                   long long &timeNs, const long timeoutUs = 100000);

    int writeStream(SoapySDR::Stream *stream, const void *const *buffs, const size_t numElems,
                    int &flags, const long long timeNs = 0, const long timeoutUs = 100000);

    int readStreamStatus(SoapySDR::Stream *stream, size_t &chanMask, int &flags, long long &timeNs,
                         const long timeoutUs);

    /*******************************************************************
     * Sensor API
     ******************************************************************/

    std::vector<std::string> listSensors(void) const;

    SoapySDR::ArgInfo getSensorInfo(const std::string &key) const;

    std::string readSensor(const std::string &key) const;

    /*******************************************************************
     * Settings API
     ******************************************************************/

    // the overloads not listed here keep their default implementation
    using SoapySDR::Device::getSettingInfo;
    using SoapySDR::Device::readSetting;
    using SoapySDR::Device::writeSetting;

    SoapySDR::ArgInfoList getSettingInfo(void) const;

    void writeSetting(const std::string &key, const std::string &value);

    std::string readSetting(const std::string &key) const;

    // "decimation" (RX) and "interpolation" (TX): the factor of the filters in the PL. Both
    // channels of a direction share it. Available with the UDP transport of the PL only.
    SoapySDR::ArgInfoList getSettingInfo(const int direction, const size_t channel) const;

    void writeSetting(const int direction, const size_t channel, const std::string &key,
                      const std::string &value);

    std::string readSetting(const int direction, const size_t channel,
                            const std::string &key) const;

    /*******************************************************************
     * Antenna API
     ******************************************************************/

    std::vector<std::string> listAntennas(const int direction, const size_t channel) const;

    void setAntenna(const int direction, const size_t channel, const std::string &name);

    std::string getAntenna(const int direction, const size_t channel) const;

    /*******************************************************************
     * Frontend corrections API
     ******************************************************************/

    bool hasDCOffsetMode(const int direction, const size_t channel) const;

    /*******************************************************************
     * Gain API
     ******************************************************************/

    std::vector<std::string> listGains(const int direction, const size_t channel) const;

    bool hasGainMode(const int direction, const size_t channel) const;

    void setGainMode(const int direction, const size_t channel, const bool automatic);

    bool getGainMode(const int direction, const size_t channel) const;

    void setGain(const int direction, const size_t channel, const double value);

    void setGain(const int direction, const size_t channel, const std::string &name,
                 const double value);

    double getGain(const int direction, const size_t channel, const std::string &name) const;

    SoapySDR::Range getGainRange(const int direction, const size_t channel,
                                 const std::string &name) const;

    /*******************************************************************
     * Frequency API
     ******************************************************************/

    void setFrequency(const int direction, const size_t channel, const std::string &name,
                      const double frequency, const SoapySDR::Kwargs &args = SoapySDR::Kwargs());

    double getFrequency(const int direction, const size_t channel, const std::string &name) const;

    SoapySDR::ArgInfoList getFrequencyArgsInfo(const int direction, const size_t channel) const;

    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const;

    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel,
                                          const std::string &name) const;

    /*******************************************************************
     * Sample Rate API
     ******************************************************************/

    void setSampleRate(const int direction, const size_t channel, const double rate);

    double getSampleRate(const int direction, const size_t channel) const;

    std::vector<double> listSampleRates(const int direction, const size_t channel) const;

    void setBandwidth(const int direction, const size_t channel, const double bw);

    double getBandwidth(const int direction, const size_t channel) const;

    std::vector<double> listBandwidths(const int direction, const size_t channel) const;

    SoapySDR::RangeList getSampleRateRange(const int direction, const size_t channel) const;

private:
    std::shared_ptr<rx_streamer> find_rx_stream(SoapySDR::Stream *handle) const;
    std::shared_ptr<tx_streamer> find_tx_stream(SoapySDR::Stream *handle) const;

    bool is_sensor_channel(struct iio_channel *chn) const;
    double double_from_buf(const char *buf) const;
    double get_sensor_value(struct iio_channel *chn) const;
    std::string id_to_unit(const std::string &id) const;
    void parse_iqnet_args(const SoapySDR::Kwargs &args);
    void parse_rate_args(const SoapySDR::Kwargs &args);

    iio_channel *phy_channel(const int direction, const size_t channel) const;
    const iqnet::Caps &board_caps();
    void check_factor(const int direction, const unsigned factor);
    bool factor_settable(const int direction) const;
    double min_phy_rate() const;
    std::string plan_sample_rate(const int direction, const double rate, const unsigned factor,
                                 long long &phy_rate, bool &x8) const;
    void apply_sample_rate(const int direction, const double rate, const unsigned factor);
    void close_streams(const int direction);

    iio_device *dev;
    iio_device *rx_dev;
    iio_device *tx_dev;
    bool gainMode[MAX_CHANNELS] = {false, false};

    // AD9361 attributes of one direction
    mutable std::mutex rx_device_mutex;
    mutable std::mutex tx_device_mutex;

    // everything about sample rates, and stream activation, which fixes the factor;
    // the arrays are indexed by direction
    std::mutex rate_mutex;
    std::atomic<unsigned> pl_factor[2];     // decimation / interpolation in the PL
    double requested_rate[2] = {0.0, 0.0};  // last setSampleRate(), 0 = never called
    bool kernel_x8[2] = {false, false};     // the FPGA data port offers the old x8 filters
    bool kernel_x8_used[2] = {false, false};

    std::mutex setup_mutex[2];        // setupStream, by direction
    mutable std::mutex stream_mutex;  // the members below, never held during I/O
    std::shared_ptr<rx_streamer> rx_stream;
    std::shared_ptr<tx_streamer> tx_stream;
    // A stream handle is a number that is never used twice, not the address of the streamer:
    // the next stream may get the same address, and an old handle must not work on it.
    uintptr_t rx_handle = 0;
    uintptr_t tx_handle = 0;
    uintptr_t last_handle = 0;

    WireFormat wire_format = WIRE_CS16;
    IqNetConfig net;
    std::mutex caps_mutex;
    iqnet::Caps caps;
    bool caps_known = false;
};
