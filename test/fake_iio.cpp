// SPDX-License-Identifier: MIT
// The part of libiio and libad9361 the module uses, without any hardware behind it.
//
// With FAKE_IIO_STATE=<file> in the environment the settings are kept in this file, so they
// survive the context and other processes see them: fake_board_server runs at the sample rate,
// and a test can look up the frequency. One setting per line, the last line is "end":
//   phy_rate=30720000
//   ad9361-phy|altvoltage0|out|frequency=433920000
//
// With FAKE_IIO_SCAN=<number> a scan ends with this error, with FAKE_IIO_SCAN=none there is not
// even a context for it. A context with a URI usb:... can be open only once at a time.

#include "fake_iio.hpp"

#include <ad9361.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iio.h>
#include <map>
#include <memory>
#include <thread>

FakeIio fake_iio;

struct iio_channel
{
    std::string device, id;
    bool output = false, enabled = false;
    std::map<std::string, std::string> attrs;
};

struct iio_device
{
    std::string name;
    std::vector<std::unique_ptr<iio_channel>> channels;

    iio_channel *add(const std::string &id, const bool output)
    {
        channels.emplace_back(new iio_channel);
        channels.back()->device = name;
        channels.back()->id = id;
        channels.back()->output = output;
        return channels.back().get();
    }
};

struct iio_context
{
    iio_device phy, rx, tx;
    bool usb = false;
};

struct iio_buffer
{
    const iio_device *dev;
    std::vector<uint8_t> data;
    ptrdiff_t step;
    std::atomic<bool> cancelled;  // libiio allows cancelling from another thread
};

static iio_context *current = nullptr;
static std::atomic<bool> usb_open(false);

// what a board that has just booted says; the port is not there until it has been selected
static void set_initial_values(iio_context *c)
{
    for (const auto &chn : c->phy.channels)
    {
        if (chn->id == "altvoltage0" || chn->id == "altvoltage1")
        {
            chn->attrs["frequency"] = chn->id == "altvoltage0" ? "2400000000" : "2450000000";
            chn->attrs["powerdown"] = "1";
            continue;
        }
        chn->attrs["rf_bandwidth"] = "18000000";
        chn->attrs["rf_bandwidth_available"] =
            chn->output ? "[200000 1 40000000]" : "[200000 1 56000000]";
        chn->attrs["hardwaregain"] = chn->output ? "-10" : "30";
        if (!chn->output)
            chn->attrs["gain_control_mode"] = "slow_attack";
    }
}

static const char *state_file()
{
    const char *const name = getenv("FAKE_IIO_STATE");
    return name != nullptr && *name != 0 ? name : nullptr;
}

static void load_state(iio_context *c)
{
    if (state_file() == nullptr)
        return;
    std::ifstream in(state_file());
    std::string line;
    while (std::getline(in, line) && line != "end")
    {
        const size_t value = line.find('=');
        if (value == std::string::npos)
            continue;
        if (line.compare(0, value, "phy_rate") == 0)
            fake_iio.phy_rate = atoll(line.c_str() + value + 1);
        for (iio_device *d : {&c->phy, &c->rx, &c->tx})
            for (const auto &chn : d->channels)
            {
                const std::string key = d->name + "|" + chn->id + (chn->output ? "|out|" : "|in|");
                if (line.compare(0, key.size(), key) == 0)
                    chn->attrs[line.substr(key.size(), value - key.size())] =
                        line.substr(value + 1);
            }
    }
}

static void save_state()
{
    if (state_file() == nullptr || current == nullptr)
        return;
    std::string text = "phy_rate=" + std::to_string(fake_iio.phy_rate) + "\n";
    for (const iio_device *d : {&current->phy, &current->rx, &current->tx})
        for (const auto &chn : d->channels)
            for (const auto &attr : chn->attrs)
                text += d->name + "|" + chn->id + (chn->output ? "|out|" : "|in|") + attr.first +
                        "=" + attr.second + "\n";
    // binary: fake_board_server of Linux also reads the file of a program that runs under wine
    std::ofstream(state_file(), std::ios::trunc | std::ios::binary) << text << "end\n";
}

static bool is_rate(const char *attr)
{
    return strcmp(attr, "sampling_frequency") == 0;
}

std::string FakeIio::attr(const std::string &device, const std::string &channel, const bool output,
                          const std::string &name) const
{
    const iio_channel *chn = iio_device_find_channel(
        iio_context_find_device(current, device.c_str()), channel.c_str(), output);
    const auto it = chn->attrs.find(name);
    return it == chn->attrs.end() ? "" : it->second;
}

unsigned FakeIio::rx_enabled() const
{
    const iio_device *rx = iio_context_find_device(current, "cf-ad9361-lpc");
    unsigned mask = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        const std::string id = "voltage" + std::to_string(i);
        if (iio_device_find_channel(rx, id.c_str(), false)->enabled)
            mask |= 1u << i;
    }
    return mask;
}

extern "C"
{

    iio_context *iio_create_context_from_uri(const char *uri)
    {
        const bool usb = strncmp(uri, "usb:", 4) == 0;
        if (!usb)  // these are opened by two threads
            fake_iio.opened.push_back(uri);
        if (usb && usb_open.exchange(true))
            return nullptr;
        current = new iio_context;
        current->usb = usb;
        current->phy.name = "ad9361-phy";
        current->rx.name = "cf-ad9361-lpc";
        current->tx.name = "cf-ad9361-dds-core-lpc";
        for (const char *id : {"voltage0", "voltage1"})
        {
            current->phy.add(id, false);
            current->phy.add(id, true);
        }
        current->phy.add("altvoltage0", true);
        current->phy.add("altvoltage1", true);
        for (int i = 0; i < (fake_iio.two_channels ? 4 : 2); i++)
        {
            current->rx.add("voltage" + std::to_string(i), false);
            current->tx.add("voltage" + std::to_string(i), true);
        }
        set_initial_values(current);
        load_state(current);
        return current;
    }

    iio_context *iio_create_network_context(const char *)
    {
        return iio_create_context_from_uri("");
    }

    iio_context *iio_create_default_context(void)
    {
        return iio_create_context_from_uri("");
    }

    void iio_context_destroy(iio_context *c)
    {
        const bool usb = c->usb;
        delete c;
        current = nullptr;
        if (usb)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));  // it takes its time
            usb_open = false;
        }
    }

    iio_device *iio_context_find_device(const iio_context *c, const char *name)
    {
        iio_context *m = const_cast<iio_context *>(c);
        for (iio_device *d : {&m->phy, &m->rx, &m->tx})
            if (d->name == name)
                return d;
        return nullptr;
    }

    void iio_library_get_version(unsigned int *major, unsigned int *minor, char tag[8])
    {
        *major = *minor = 0;
        strcpy(tag, "fake");
    }

    int iio_context_get_version(const iio_context *, unsigned int *major, unsigned int *minor,
                                char tag[8])
    {
        iio_library_get_version(major, minor, tag);
        return 0;
    }

    unsigned int iio_context_get_attrs_count(const iio_context *)
    {
        return 0;
    }

    int iio_context_get_attr(const iio_context *, unsigned int, const char **, const char **)
    {
        return -ENOENT;
    }

    const char *iio_context_get_attr_value(const iio_context *, const char *)
    {
        return nullptr;
    }

    unsigned int iio_device_get_channels_count(const iio_device *d)
    {
        return unsigned(d->channels.size());
    }

    iio_channel *iio_device_get_channel(const iio_device *d, unsigned int i)
    {
        return d->channels[i].get();
    }

    iio_channel *iio_device_find_channel(const iio_device *d, const char *id, bool output)
    {
        for (const auto &c : d->channels)
            if (c->id == id && c->output == output)
                return c.get();
        return nullptr;
    }

    int iio_device_set_kernel_buffers_count(const iio_device *, unsigned int)
    {
        return 0;
    }

    bool iio_channel_is_output(const iio_channel *c)
    {
        return c->output;
    }

    const char *iio_channel_get_name(const iio_channel *)
    {
        return nullptr;
    }

    void iio_channel_enable(iio_channel *c)
    {
        c->enabled = true;
    }

    void iio_channel_disable(iio_channel *c)
    {
        c->enabled = false;
    }

    const char *iio_channel_find_attr(const iio_channel *, const char *name)
    {
        return name;  // like the kernel, which has the file but may fail to read it
    }

    ssize_t iio_channel_attr_read(const iio_channel *c, const char *attr, char *dst, size_t len)
    {
        if (strcmp(attr, "sampling_frequency_available") == 0)
            return fake_iio.x8_offered
                       ? snprintf(dst, len, "%lld %lld", fake_iio.phy_rate, fake_iio.phy_rate / 8)
                       : -ENODEV;
        const auto it = c->attrs.find(attr);
        return it == c->attrs.end() ? -ENOENT : snprintf(dst, len, "%s", it->second.c_str());
    }

    ssize_t iio_channel_attr_write(const iio_channel *c, const char *attr, const char *src)
    {
        const_cast<iio_channel *>(c)->attrs[attr] = src;
        save_state();
        return ssize_t(strlen(src));
    }

    int iio_channel_attr_write_bool(const iio_channel *c, const char *attr, bool val)
    {
        return iio_channel_attr_write(c, attr, val ? "1" : "0") > 0 ? 0 : -EIO;
    }

    int iio_channel_attr_read_longlong(const iio_channel *c, const char *attr, long long *val)
    {
        if (is_rate(attr))
        {
            const bool x8 = (c->device == "cf-ad9361-lpc" && fake_iio.x8_rx) ||
                            (c->device == "cf-ad9361-dds-core-lpc" && fake_iio.x8_tx);
            *val = fake_iio.phy_rate / (x8 ? 8 : 1);
            return 0;
        }
        const auto it = c->attrs.find(attr);
        if (it == c->attrs.end())
            return -ENOENT;
        *val = atoll(it->second.c_str());
        return 0;
    }

    int iio_channel_attr_write_longlong(const iio_channel *c, const char *attr, long long val)
    {
        if (is_rate(attr))
        {
            if (c->device == "ad9361-phy")
                fake_iio.phy_rate = val;
            else if (!fake_iio.x8_offered)
                return -EINVAL;
            else
                (c->output ? fake_iio.x8_tx : fake_iio.x8_rx) = val < fake_iio.phy_rate;
            save_state();
            return 0;
        }
        iio_channel_attr_write(c, attr, std::to_string(val).c_str());
        return 0;
    }

    int ad9361_set_bb_rate(iio_device *, unsigned long rate)
    {
        if (rate < 520833 || rate > 61440000)
            return -EINVAL;
        fake_iio.phy_rate = (long long)rate;
        save_state();
        return 0;
    }

    iio_buffer *iio_device_create_buffer(const iio_device *d, size_t samples, bool)
    {
        iio_buffer *b = new iio_buffer;
        b->dev = d;
        b->step = 0;
        b->cancelled = false;
        fake_iio.enabled.clear();
        for (const auto &c : d->channels)
        {
            if (c->enabled)
            {
                b->step += 2;
                fake_iio.enabled.push_back(c->id);
            }
        }
        b->data.resize(samples * size_t(b->step), 0xAA);
        return b;
    }

    void iio_buffer_destroy(iio_buffer *b)
    {
        delete b;
    }

    void iio_buffer_cancel(iio_buffer *b)
    {
        b->cancelled = true;
    }

    ssize_t iio_buffer_refill(iio_buffer *b)
    {
        if (b->cancelled || !fake_iio.rx_source)
            return -EBADF;
        fake_iio.rx_source(b->data.data(), b->data.size());
        return ssize_t(b->data.size());
    }

    ssize_t iio_buffer_push(iio_buffer *b)
    {
        fake_iio.tx_data.insert(fake_iio.tx_data.end(), b->data.begin(), b->data.end());
        fake_iio.tx_pushes++;
        std::fill(b->data.begin(), b->data.end(), 0xAA);  // stale data must not go out again
        return ssize_t(b->data.size());
    }

    void iio_strerror(int err, char *dst, size_t len)
    {
        snprintf(dst, len, "%s", strerror(err));
    }

    iio_scan_context *iio_create_scan_context(const char *, unsigned int)
    {
        fake_iio.scans++;
        const char *const error = getenv("FAKE_IIO_SCAN");
        if (error != nullptr && strcmp(error, "none") == 0)
            return nullptr;
        return reinterpret_cast<iio_scan_context *>(&fake_iio);
    }

    void iio_scan_context_destroy(iio_scan_context *)
    {
    }

    ssize_t iio_scan_context_get_info_list(iio_scan_context *, iio_context_info ***list)
    {
        if (const char *const error = getenv("FAKE_IIO_SCAN"))
            return atoi(error);
        static iio_context_info *one[] = {reinterpret_cast<iio_context_info *>(&fake_iio)};
        *list = one;
        return 1;
    }

    void iio_context_info_list_free(iio_context_info **)
    {
    }

    const char *iio_context_info_get_description(const iio_context_info *)
    {
        return "127.0.0.1 (Fake PlutoSDR)";
    }

    const char *iio_context_info_get_uri(const iio_context_info *)
    {
        return "ip:127.0.0.1";
    }

    void *iio_buffer_start(const iio_buffer *b)
    {
        return const_cast<uint8_t *>(b->data.data());
    }

}  // extern "C"
