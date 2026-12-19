#include "SoapyPlutoSDR.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
// TODO: Need to be a power of 2 for maximum efficiency ?
#define DEFAULT_RX_BUFFER_SIZE (1 << 16)

#define MAX_BUFF_SIZE 32000000LL
#define MAX_TOTAL_SIZE 24000000LL
#define MAX_CNT 64

static const uint8_t CS12_MAGIC[20] = {0xA1, 0x5C, 0x1E, 0xAB, 0xD2, 0xC5, 0xEF, 0x12, 0x37, 0x9A,
                                       0x4D, 0x6B, 0xE1, 0xF0, 0x8A, 0x3C, 0x56, 0x7D, 0x91, 0x24};

static const char *wire_name(const WireFormat w)
{
    return w == WIRE_CS8 ? "CS8" : w == WIRE_CS12 ? "CS12" : "CS16";
}

StreamChannels::StreamChannels(const std::vector<size_t> &channels)
{
    // default to channel 0, if none were specified
    const std::vector<size_t> list = channels.empty() ? std::vector<size_t>{0} : channels;
    for (const size_t chan : list)
    {
        if (chan >= MAX_CHANNELS || (mask & (1u << chan)) != 0)
            throw std::runtime_error("invalid channel list: use 0, 1 or both");
        mask |= 1u << chan;
    }
    for (size_t chan = 0; chan < MAX_CHANNELS; chan++)
    {
        if ((mask & (1u << chan)) == 0)
            continue;
        channel[count] = chan;
        buffer[count] = size_t(std::find(list.begin(), list.end(), chan) - list.begin());
        count++;
    }
}

std::vector<std::string> SoapyPlutoSDR::getStreamFormats(const int direction,
                                                         const size_t channel) const
{
    std::vector<std::string> formats;

    formats.push_back(SOAPY_SDR_CS8);
    formats.push_back(SOAPY_SDR_CS12);
    formats.push_back(SOAPY_SDR_CS16);
    formats.push_back(SOAPY_SDR_CF32);

    return formats;
}

std::string SoapyPlutoSDR::getNativeStreamFormat(const int direction, const size_t channel,
                                                 double &fullScale) const
{
    if (direction == SOAPY_SDR_RX)
    {

        fullScale = 2048;  // RX expects 12 bit samples LSB aligned
    }
    else if (direction == SOAPY_SDR_TX)
    {
        fullScale = 32768;  // TX expects 12 bit samples MSB aligned
    }
    return SOAPY_SDR_CS16;
}

SoapySDR::ArgInfoList SoapyPlutoSDR::getStreamArgsInfo(const int direction,
                                                       const size_t channel) const
{
    SoapySDR::ArgInfoList streamArgs;

    return streamArgs;
}

// The shared pointer keeps the streamer alive while a call in another thread uses it.
std::shared_ptr<rx_streamer> SoapyPlutoSDR::find_rx_stream(SoapySDR::Stream *handle) const
{
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (handle != nullptr && reinterpret_cast<uintptr_t>(handle) == rx_handle)
        return rx_stream;
    return nullptr;
}

std::shared_ptr<tx_streamer> SoapyPlutoSDR::find_tx_stream(SoapySDR::Stream *handle) const
{
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (handle != nullptr && reinterpret_cast<uintptr_t>(handle) == tx_handle)
        return tx_stream;
    return nullptr;
}

// Drop the stream of one direction. It counts as open until its resources are free.
void SoapyPlutoSDR::close_streams(const int direction)
{
    std::shared_ptr<rx_streamer> rx;
    std::shared_ptr<tx_streamer> tx;
    {
        std::lock_guard<std::mutex> lock(stream_mutex);
        if (direction == SOAPY_SDR_RX)
            rx = rx_stream;
        else
            tx = tx_stream;
    }
    if (rx)
        rx->close();
    if (tx)
        tx->close();

    std::lock_guard<std::mutex> lock(stream_mutex);
    if (rx && rx_stream == rx)
    {
        rx_stream.reset();
        rx_handle = 0;
    }
    if (tx && tx_stream == tx)
    {
        tx_stream.reset();
        tx_handle = 0;
    }
}

SoapySDR::Stream *SoapyPlutoSDR::setupStream(const int direction, const std::string &format,
                                             const std::vector<size_t> &channels,
                                             const SoapySDR::Kwargs &args)
{

    // check the format
    plutosdrStreamFormat streamFormat;
    if (format == SOAPY_SDR_CF32)
        streamFormat = PLUTO_SDR_CF32;
    else if (format == SOAPY_SDR_CS16)
        streamFormat = PLUTO_SDR_CS16;
    else if (format == SOAPY_SDR_CS12)
        streamFormat = PLUTO_SDR_CS12;
    else if (format == SOAPY_SDR_CS8)
        streamFormat = PLUTO_SDR_CS8;
    else
        throw std::runtime_error(
            "setupStream invalid format '" + format +
            "' -- Only CS8, CS12, CS16 and CF32 are supported by SoapyPlutoSDR module.");
    SoapySDR_logf(SOAPY_SDR_INFO, "Using format %s.", format.c_str());

    if (direction != SOAPY_SDR_RX && direction != SOAPY_SDR_TX)
        return nullptr;

    // Taking over the open stream would silently give its user the data of other channels
    std::lock_guard<std::mutex> setup(setup_mutex[direction]);
    {
        std::lock_guard<std::mutex> lock(stream_mutex);
        if (direction == SOAPY_SDR_RX ? rx_stream != nullptr : tx_stream != nullptr)
            throw std::runtime_error(
                std::string("setupStream: there is one ") +
                (direction == SOAPY_SDR_RX ? "RX" : "TX") +
                " stream and it is open; call closeStream() first, and for both channels pass "
                "{0, 1} to one setupStream()");
    }

    const StreamChannels chans(channels);
    const size_t available = getNumChannels(direction);
    if (chans.channel[chans.count - 1] >= available)
        throw std::runtime_error("setupStream: the device has " + std::to_string(available) +
                                 " channel(s) in this direction");

    // Ask the board before streaming: the answer to START is only an error code by then.
    // A plain one-channel RX stream works with every firmware and needs no question.
    const bool udp = direction == SOAPY_SDR_RX ? net.enabled : net.tx_enabled;
    if (udp && direction == SOAPY_SDR_TX && !board_caps().tx)
        throw std::runtime_error(
            "the board firmware cannot transmit from UDP (no TX streamer in the PL); use "
            "tezuka_tx_transport=iio");
    if (udp && chans.mask != 1 && board_caps().channels < 2)
        throw std::runtime_error("the board firmware streams channel 0 only over UDP");

    if (direction == SOAPY_SDR_RX)
    {
        {
            std::lock_guard<std::mutex> lock(rx_device_mutex);
            iio_channel_attr_write_bool(iio_device_find_channel(dev, "altvoltage0", true),
                                        "powerdown", false);  // Turn ON RX LO
        }

        std::shared_ptr<rx_streamer> stream =
            std::make_shared<rx_streamer>(rx_dev, streamFormat, wire_format, channels, args, net);

        std::lock_guard<std::mutex> lock(stream_mutex);
        rx_stream = stream;
        rx_handle = ++last_handle;
        return reinterpret_cast<SoapySDR::Stream *>(rx_handle);
    }

    else if (direction == SOAPY_SDR_TX)
    {
        {
            std::lock_guard<std::mutex> lock(tx_device_mutex);
            iio_channel_attr_write_bool(iio_device_find_channel(dev, "altvoltage1", true),
                                        "powerdown", false);  // Turn ON TX LO
        }

        std::shared_ptr<tx_streamer> stream =
            std::make_shared<tx_streamer>(tx_dev, streamFormat, wire_format, channels, args, net);

        std::lock_guard<std::mutex> lock(stream_mutex);
        tx_stream = stream;
        tx_handle = ++last_handle;
        return reinterpret_cast<SoapySDR::Stream *>(tx_handle);
    }

    return nullptr;
}

void SoapyPlutoSDR::closeStream(SoapySDR::Stream *handle)
{
    if (const std::shared_ptr<rx_streamer> rx = find_rx_stream(handle))
    {
        close_streams(SOAPY_SDR_RX);

        std::lock_guard<std::mutex> lock(rx_device_mutex);
        iio_channel_attr_write_bool(iio_device_find_channel(dev, "altvoltage0", true), "powerdown",
                                    true);  // Turn OFF RX LO
    }
    else if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
    {
        tx->stop();
        close_streams(SOAPY_SDR_TX);

        std::lock_guard<std::mutex> lock(tx_device_mutex);
        iio_channel_attr_write_bool(iio_device_find_channel(dev, "altvoltage1", true), "powerdown",
                                    true);  // Turn OFF TX LO
    }
}

size_t SoapyPlutoSDR::getStreamMTU(SoapySDR::Stream *handle) const
{
    if (const std::shared_ptr<rx_streamer> rx = find_rx_stream(handle))
        return rx->get_mtu_size();
    if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
        return tx->get_mtu_size();
    return 0;
}

int SoapyPlutoSDR::activateStream(SoapySDR::Stream *handle, const int flags,
                                  const long long timeNs, const size_t numElems)
{
    if (flags & ~SOAPY_SDR_END_BURST)
        return SOAPY_SDR_NOT_SUPPORTED;

    // the factor must not change between here and the stream being active
    std::lock_guard<std::mutex> lock(rate_mutex);
    if (const std::shared_ptr<rx_streamer> rx = find_rx_stream(handle))
    {
        rx->set_decimation(pl_factor[SOAPY_SDR_RX]);
        return rx->start(flags, timeNs, numElems);
    }
    if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
        return tx->start(pl_factor[SOAPY_SDR_TX]);

    return SOAPY_SDR_STREAM_ERROR;
}

int SoapyPlutoSDR::deactivateStream(SoapySDR::Stream *handle, const int flags,
                                    const long long timeNs)
{
    if (const std::shared_ptr<rx_streamer> rx = find_rx_stream(handle))
        return rx->stop(flags, timeNs);
    if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
        return tx->stop();

    return SOAPY_SDR_STREAM_ERROR;
}

int SoapyPlutoSDR::readStream(SoapySDR::Stream *handle, void *const *buffs, const size_t numElems,
                              int &flags, long long &timeNs, const long timeoutUs)
{
    if (const std::shared_ptr<rx_streamer> rx = find_rx_stream(handle))
        return rx->recv(buffs, numElems, flags, timeNs, timeoutUs);
    return SOAPY_SDR_NOT_SUPPORTED;
}

int SoapyPlutoSDR::writeStream(SoapySDR::Stream *handle, const void *const *buffs,
                               const size_t numElems, int &flags, const long long timeNs,
                               const long timeoutUs)
{
    if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
        return tx->send(buffs, numElems, flags, timeNs, timeoutUs);
    return SOAPY_SDR_NOT_SUPPORTED;
}

int SoapyPlutoSDR::readStreamStatus(SoapySDR::Stream *handle, size_t &chanMask, int &flags,
                                    long long &timeNs, const long timeoutUs)
{
    if (const std::shared_ptr<tx_streamer> tx = find_tx_stream(handle))
        return tx->read_status(chanMask, flags, timeNs, timeoutUs);
    return SOAPY_SDR_NOT_SUPPORTED;  // RX overflows are reported by readStream()
}

void rx_streamer::set_buffer_size_by_samplerate(const size_t samplerate)
{
    if (udp)
        return;  // no IIO buffer on the host side, MTU is fixed by the datagram batch

    size_t blockSize = samplerate / 8LL;
    blockSize = std::max<size_t>((blockSize >> 12) << 12, 4096);
    if (blockSize > MAX_BUFF_SIZE)
        blockSize = MAX_BUFF_SIZE;
    size_t kernel_buffer_cnt = MAX_TOTAL_SIZE / (blockSize);
    if (kernel_buffer_cnt > MAX_CNT)
        kernel_buffer_cnt = MAX_CNT;

    blockSize = blockSize / (4 * nch);
    this->set_buffer_size(blockSize, kernel_buffer_cnt);

    SoapySDR_logf(SOAPY_SDR_INFO, "Auto setting Buffer Size: %lu with %lu kernel ",
                  (unsigned long)blockSize, (unsigned long)kernel_buffer_cnt);

    // Recompute MTU from buffer size change.
    // We always set MTU size = Buffer Size.
    // On buffer size adjustment to sample rate,
    // MTU can be changed accordingly safely here.
    // set_mtu_size(this->buffer_size);
    set_mtu_size(wire_format == WIRE_CS12 ? this->buffer_size * 2 / 3 : this->buffer_size);
}

void rx_streamer::set_mtu_size(const size_t mtu_size)
{

    this->mtu_size = mtu_size;

    SoapySDR_logf(SOAPY_SDR_INFO, "Set MTU Size: %lu", (unsigned long)mtu_size);
}

rx_streamer::rx_streamer(const iio_device *_dev, const plutosdrStreamFormat _format,
                         const WireFormat _wire_format, const std::vector<size_t> &channels,
                         const SoapySDR::Kwargs &args, const IqNetConfig &net)
    : dev(_dev), buffer_size(DEFAULT_RX_BUFFER_SIZE), buf(nullptr), format(_format),
      wire_format(_wire_format), chans(channels), nch(chans.count), chan_mask(chans.mask),
      mtu_size(DEFAULT_RX_BUFFER_SIZE)

{
    if (dev == nullptr)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "cf-ad9361-lpc not found!");
        throw std::runtime_error("cf-ad9361-lpc not found!");
    }
    unsigned int nb_channels = iio_device_get_channels_count(dev), i;
    for (i = 0; i < nb_channels; i++)
        iio_channel_disable(iio_device_get_channel(dev, i));

    // the PL selects the packing from the I/Q enable bits of each RX channel:
    // I+Q -> CS16, I only -> CS8, Q only -> CS12
    const bool enable_i = wire_format != WIRE_CS12;
    const bool enable_q = wire_format != WIRE_CS8;
    SoapySDR_logf(SOAPY_SDR_INFO, "RX wire format: %s, channel mask %u", wire_name(wire_format),
                  chan_mask);

    for (size_t c = 0; c < nch; c++)
    {
        for (unsigned int k = 0; k < 2; k++)
        {
            if ((k == 0 && !enable_i) || (k == 1 && !enable_q))
                continue;

            const std::string name = "voltage" + std::to_string(chans.channel[c] * 2 + k);
            struct iio_channel *chn = iio_device_find_channel(dev, name.c_str(), false);
            if (chn == nullptr)
            {
                SoapySDR_logf(SOAPY_SDR_ERROR, "RX channel %s not found!", name.c_str());
                throw std::runtime_error("RX channel " + name + " not found!");
            }
            iio_channel_enable(chn);
            channel_list.push_back(chn);
        }
    }

    if (net.enabled)
    {
        // the board's iqnet service owns the IIO buffer: do not create one here
        udp_open(net);
        set_mtu_size(udp_mtu());
    }
    else if (args.count("bufflen") != 0)
    {

        try
        {
            size_t bufferLength = std::stoi(args.at("bufflen"));
            if (bufferLength > 0)
                this->set_buffer_size(bufferLength, 8);
        }
        catch (const std::invalid_argument &)
        {
        }
    }
    else
    {

        long long samplerate = 0;

        iio_channel_attr_read_longlong(iio_device_find_channel(dev, "voltage0", false),
                                       "sampling_frequency", &samplerate);

        this->set_buffer_size_by_samplerate(samplerate);
    }
}

rx_streamer::~rx_streamer()
{
    close();
}

void rx_streamer::close()
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_locked();

    std::lock_guard<std::mutex> lock(io_mutex);
    if (closed)
        return;
    closed = true;
    if (udp)
        udp_close();
    for (iio_channel *chn : channel_list)
        iio_channel_disable(chn);
}

bool rx_streamer::is_sync_burst(const uint8_t *b) const
{
    // the sync burst replaces the same burst of every channel
    for (size_t ch = 0; ch < nch; ch++)
        for (size_t k = 0; k < sizeof(CS12_MAGIC); k += 4)
            if (memcmp(b + k * nch + 4 * ch, CS12_MAGIC + k, 4) != 0)
                return false;
    return true;
}

void rx_streamer::decode_cs12(const uint8_t *d, const size_t len)
{
    const size_t burst = wire_unit_bytes(WIRE_CS12, nch);
    const size_t counter_pos = sizeof(CS12_MAGIC) * nch;
    size_t p = 0;
    while (true)
    {
        if (!synced)
        {
            while (p + burst <= len && !is_sync_burst(d + p))
                p++;
            if (p + burst > len)
            {
                // a sync burst may straddle the refill boundary
                carry.assign(d + p, d + len);
                return;
            }
            for (size_t ch = 0; ch < nch; ch++)
                last_counter[ch] = iqnet::get_le32(d + p + counter_pos + 4 * ch);
            p += burst;
            bursts_since_sync = 0;
            synced = true;
            continue;
        }

        const size_t available = (len - p) / burst;
        if (available == 0)
        {
            carry.assign(d + p, d + len);
            return;
        }

        const size_t data_bursts = CS12_BURSTS_PER_SYNC - 1 - bursts_since_sync;
        if (data_bursts == 0)
        {
            const uint8_t *b = d + p;
            if (!is_sync_burst(b))
            {
                // alignment lost (e.g. DMA overflow): rescan from here
                synced = false;
                overflow = true;
                continue;
            }
            for (size_t ch = 0; ch < nch; ch++)
            {
                const uint32_t counter = iqnet::get_le32(b + counter_pos + 4 * ch);
                if (counter != last_counter[ch] + 1)
                    overflow = true;
                last_counter[ch] = counter;
            }
            bursts_since_sync = 0;
            p += burst;
            continue;
        }

        const size_t n = std::min(available, data_bursts);
        for (size_t ch = 0; ch < nch; ch++)
        {
            const size_t old = iq[ch].size();
            iq[ch].resize(old + n * 2 * CS12_BURST_SAMPLES);
            rx_unpack(WIRE_CS12, d + p, nch, ch, iq[ch].data() + old, n * CS12_BURST_SAMPLES);
        }
        bursts_since_sync += uint32_t(n);
        p += n * burst;
    }
}

int rx_streamer::recv_cs12(void *const *buffs, const size_t numElems)
{
    while (iq_pos * 2 >= iq[0].size())
    {
        clear_iq();
        if (!buf)
            return 0;

        ssize_t ret = iio_buffer_refill(buf);
        if (ret < 0)
            return SOAPY_SDR_TIMEOUT;

        const uint8_t *src = (const uint8_t *)iio_buffer_start(buf);
        work.assign(carry.begin(), carry.end());
        work.insert(work.end(), src, src + ret);
        carry.clear();
        decode_cs12(work.data(), work.size());
    }

    if (overflow)
    {
        overflow = false;
        return SOAPY_SDR_OVERFLOW;  // decoded data stays queued for the next call
    }

    return int(output_iq(buffs, 0, numElems));
}

// copy up to numElems decoded CS12 IQ pairs from the iq queues to element `offset` of buffs
size_t rx_streamer::output_iq(void *const *buffs, const size_t offset, const size_t numElems)
{
    const size_t n = std::min(numElems, iq[0].size() / 2 - iq_pos);
    if (n == 0)
        return 0;
    for (size_t ch = 0; ch < nch; ch++)
        rx_to_host(format, iq[ch].data() + iq_pos * 2,
                   (uint8_t *)buffs[chans.buffer[ch]] + offset * host_elem_size(format), n);
    iq_pos += n;
    return n;
}

void rx_streamer::convert_direct(const uint8_t *src, void *const *buffs, const size_t offset,
                                 const size_t items)
{
    void *dst[MAX_CHANNELS] = {nullptr, nullptr};
    for (size_t ch = 0; ch < nch; ch++)
        dst[ch] = (uint8_t *)buffs[chans.buffer[ch]] + offset * host_elem_size(format);
    rx_convert(wire_format, format, src, nch, dst, items);
}

void rx_streamer::clear_iq()
{
    for (std::vector<int16_t> &v : iq)
        v.clear();
    iq_pos = 0;
}

void rx_streamer::reset_cs12()
{
    clear_iq();
    carry.clear();
    synced = false;
    bursts_since_sync = 0;
    overflow = false;
}

int rx_streamer::recv(void *const *buffs, const size_t numElems, int &flags, long long &timeNs,
                      const long timeoutUs)
{
    std::lock_guard<std::mutex> lock(io_mutex);

    if (closed)
        return SOAPY_SDR_STREAM_ERROR;

    if (udp)
        return udp_recv(buffs, numElems, timeoutUs);

    if (wire_format == WIRE_CS12)
        return recv_cs12(buffs, numElems);

    if (!buf)
        return 0;

    const size_t item = wire_unit_bytes(wire_format, nch);
    if (items_in_buffer == 0)
    {
        ssize_t ret = iio_buffer_refill(buf);
        if (ret < 0)
            return SOAPY_SDR_TIMEOUT;

        items_in_buffer = size_t(ret) / item;
        byte_offset = 0;
    }

    const size_t items = std::min(items_in_buffer, numElems);
    convert_direct((const uint8_t *)iio_buffer_start(buf) + byte_offset, buffs, 0, items);
    items_in_buffer -= items;
    byte_offset += items * item;

    return int(items);
}

int rx_streamer::start(const int flags, const long long timeNs, const size_t numElems)
{
    std::lock_guard<std::mutex> control(control_mutex);
    if (closed)
        return SOAPY_SDR_STREAM_ERROR;

    // force proper stop before
    stop_locked();

    std::lock_guard<std::mutex> lock(io_mutex);
    if (udp)
    {
        const int r = udp_start();
        active = r == 0;
        return r;
    }

    // re-create buffer
    buf = iio_device_create_buffer(dev, buffer_size, false);

    if (!buf)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "Unable to create buffer!");
        throw std::runtime_error("Unable to create buffer!\n");
    }
    active = true;

    return 0;
}

int rx_streamer::stop(const int flags, const long long timeNs)
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_locked();
    return 0;
}

// control_mutex is held. recv() may be blocked in another thread: get it out first.
void rx_streamer::stop_locked()
{
    interrupted = true;
    if (udp)
        udp_interrupt();
    if (buf)
        iio_buffer_cancel(buf);

    std::lock_guard<std::mutex> lock(io_mutex);
    if (udp)
    {
        udp_stop();
        udp_resume();
    }
    if (buf)
    {
        iio_buffer_destroy(buf);
        buf = nullptr;
    }

    items_in_buffer = 0;
    byte_offset = 0;
    reset_cs12();
    interrupted = false;
    active = false;
}

void rx_streamer::set_buffer_size(const size_t _buffer_size, const size_t num_kernel)
{
    std::lock_guard<std::mutex> control(control_mutex);
    if (closed)
        return;

    if (!buf || this->buffer_size != _buffer_size)
    {
        // a stream that runs keeps running on the new buffer
        const bool was_active = active;
        stop_locked();

        std::lock_guard<std::mutex> lock(io_mutex);
        iio_device_set_kernel_buffers_count(dev, (unsigned int)num_kernel);
        buf = iio_device_create_buffer(dev, _buffer_size, false);
        if (!buf)
        {
            SoapySDR_logf(SOAPY_SDR_ERROR, "Unable to create buffer!");
            throw std::runtime_error("Unable to create buffer!\n");
        }
        active = was_active;
    }

    this->buffer_size = _buffer_size;
}

size_t rx_streamer::get_mtu_size()
{
    if (udp)
        return udp_mtu();
    return this->mtu_size;
}

tx_streamer::tx_streamer(const iio_device *_dev, const plutosdrStreamFormat _format,
                         const WireFormat wire_format, const std::vector<size_t> &channels,
                         const SoapySDR::Kwargs &args, const IqNetConfig &net)
    : dev(_dev), format(_format), chans(channels), nch(chans.count), buf(nullptr)
{

    if (dev == nullptr)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "cf-ad9361-dds-core-lpc not found!");
        throw std::runtime_error("cf-ad9361-dds-core-lpc not found!");
    }

    if (net.tx_enabled)
    {
        // the board's iqnet service owns the IIO buffer: do not create one here
        udp.reset(new iqnet::UdpTx(net, format, wire_format, chans.mask));
        SoapySDR_logf(SOAPY_SDR_INFO, "TX wire format: %s, channel mask %u",
                      wire_name(wire_format), chans.mask);
        return;
    }

    unsigned int nb_channels = iio_device_get_channels_count(dev), i;
    for (i = 0; i < nb_channels; i++)
        iio_channel_disable(iio_device_get_channel(dev, i));

    for (size_t c = 0; c < nch; c++)
    {
        for (size_t k = 0; k < 2; k++)
        {
            const std::string name = "voltage" + std::to_string(chans.channel[c] * 2 + k);
            struct iio_channel *chn = iio_device_find_channel(dev, name.c_str(), true);
            if (chn == nullptr)
            {
                SoapySDR_logf(SOAPY_SDR_ERROR, "TX channel %s not found!", name.c_str());
                throw std::runtime_error("TX channel " + name + " not found!");
            }
            iio_channel_enable(chn);
            channel_list.push_back(chn);
        }
    }

    size_t bufferLength = 0;
    if (args.count("bufflen") != 0)
    {
        try
        {
            bufferLength = size_t(std::max(0, std::stoi(args.at("bufflen"))));
        }
        catch (const std::invalid_argument &)
        {
        }
    }
    if (bufferLength > 0)
    {
        create_buffer(bufferLength, 8);
    }
    else
    {
        const size_t block = 1024 * 1280;  // bytes
        create_buffer(block / (4 * nch), MAX_TOTAL_SIZE / block);
    }
}

tx_streamer::~tx_streamer()
{
    close();
}

void tx_streamer::close()
{
    std::lock_guard<std::mutex> control(control_mutex);
    if (closed)
        return;
    closed = true;
    if (udp)
    {
        udp->stop(false);
        return;
    }

    std::lock_guard<std::mutex> lock(io_mutex);
    active = false;
    if (buf)
        iio_buffer_destroy(buf);
    buf = nullptr;
    for (iio_channel *chn : channel_list)
        iio_channel_disable(chn);
}

int tx_streamer::start(const unsigned interp)
{
    std::lock_guard<std::mutex> control(control_mutex);
    if (closed)
        return SOAPY_SDR_STREAM_ERROR;
    if (udp)
        return udp->start(interp);
    active = true;
    return 0;
}

int tx_streamer::stop()
{
    if (udp)
    {
        udp->stop(true);
        return 0;
    }

    std::lock_guard<std::mutex> lock(io_mutex);
    active = false;
    return std::min(send_buf(), 0);
}

bool tx_streamer::is_active() const
{
    return udp ? udp->is_started() : bool(active);
}

int tx_streamer::send(const void *const *buffs, const size_t numElems, int &flags,
                      const long long timeNs, const long timeoutUs)

{
    const bool end_burst = (flags & SOAPY_SDR_END_BURST) != 0;
    const void *src[MAX_CHANNELS] = {nullptr, nullptr};
    if (numElems != 0)
        for (size_t ch = 0; ch < nch; ch++)
            src[ch] = buffs[chans.buffer[ch]];

    if (udp)
        return udp->send(src, numElems, end_burst, timeoutUs);

    std::lock_guard<std::mutex> lock(io_mutex);
    if (!buf)
        return SOAPY_SDR_STREAM_ERROR;  // closed
    const size_t items = std::min(buffer_size - items_in_buffer, numElems);
    if (items != 0)
        tx_convert_cs16(format, src, nch,
                        (uint8_t *)iio_buffer_start(buf) + items_in_buffer * 4 * nch, items);
    items_in_buffer += items;

    if (items_in_buffer == buffer_size || (end_burst && items == numElems))
    {
        const int ret = send_buf();
        if (ret < 0)
            return ret;
    }

    return int(items);
}

// Push what the buffer holds, the rest of it as zeros. Returns 0 or a SOAPY_SDR_* error.
int tx_streamer::send_buf()
{
    if (!buf || items_in_buffer == 0)
        return 0;

    const size_t used = items_in_buffer * 4 * nch;
    memset((uint8_t *)iio_buffer_start(buf) + used, 0, buffer_size * 4 * nch - used);

    const ssize_t ret = iio_buffer_push(buf);
    items_in_buffer = 0;
    if (ret < 0)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "TX buffer push: %s", strerror(int(-ret)));
        return ret == -ETIMEDOUT ? SOAPY_SDR_TIMEOUT : SOAPY_SDR_STREAM_ERROR;
    }
    return 0;
}

int tx_streamer::read_status(size_t &chanMask, int &flags, long long &timeNs, const long timeoutUs)
{
    if (!udp)
        return SOAPY_SDR_NOT_SUPPORTED;
    flags = 0;
    timeNs = 0;
    chanMask = chans.mask;
    return udp->wait_status(timeoutUs);
}

void tx_streamer::create_buffer(const size_t _buffer_size, const size_t num_kernel)
{
    iio_device_set_kernel_buffers_count(dev, (unsigned int)num_kernel);
    buf = iio_device_create_buffer(dev, _buffer_size, false);
    if (!buf)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "Unable to create buffer!");
        throw std::runtime_error("Unable to create buffer!\n");
    }
    buffer_size = _buffer_size;
    SoapySDR_logf(SOAPY_SDR_INFO, "TX buffer: %lu samples, %lu kernel buffers",
                  (unsigned long)_buffer_size, (unsigned long)num_kernel);
}

size_t tx_streamer::get_mtu_size()
{
    if (udp)
        return udp->mtu();
    return 4096;
}
