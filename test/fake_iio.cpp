// SPDX-License-Identifier: MIT
// The part of libiio and libad9361 the module uses, without any hardware behind it.

#include "fake_iio.hpp"

#include <ad9361.h>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iio.h>
#include <map>
#include <memory>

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
};

struct iio_buffer
{
    const iio_device *dev;
    std::vector<uint8_t> data;
    ptrdiff_t step;
    std::atomic<bool> cancelled;  // libiio allows cancelling from another thread
};

static iio_context *current = nullptr;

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

    iio_context *iio_create_context_from_uri(const char *)
    {
        current = new iio_context;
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
        delete c;
        current = nullptr;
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

    ssize_t iio_channel_attr_read(const iio_channel *, const char *attr, char *dst, size_t len)
    {
        if (strcmp(attr, "sampling_frequency_available") != 0 || !fake_iio.x8_offered)
            return -ENODEV;
        return snprintf(dst, len, "%lld %lld", fake_iio.phy_rate, fake_iio.phy_rate / 8);
    }

    ssize_t iio_channel_attr_write(const iio_channel *c, const char *attr, const char *src)
    {
        const_cast<iio_channel *>(c)->attrs[attr] = src;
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

    void *iio_buffer_start(const iio_buffer *b)
    {
        return const_cast<uint8_t *>(b->data.data());
    }

}  // extern "C"
