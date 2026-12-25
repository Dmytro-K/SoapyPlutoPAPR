// SPDX-License-Identifier: MIT
// Control side of the fake libiio: what the tests feed in and look at.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

struct FakeIio
{
    bool two_channels = true;
    bool x8_offered = false;  // sampling_frequency_available of the FPGA data ports
    long long phy_rate = 30720000;
    bool x8_rx = false, x8_tx = false;

    std::function<void(uint8_t *, size_t)> rx_source;  // fills one RX buffer
    std::vector<uint8_t> tx_data;                      // everything pushed to TX
    size_t tx_pushes = 0;
    size_t scans = 0;                  // searches for devices
    std::vector<std::string> opened;   // URIs of the contexts
    std::vector<std::string> enabled;  // channels enabled when the last buffer was created

    void reset()
    {
        *this = FakeIio();
    }
    std::string attr(const std::string &device, const std::string &channel, bool output,
                     const std::string &name) const;
    unsigned rx_enabled() const;  // scan elements enabled now, bit 0 is voltage0
};

extern FakeIio fake_iio;
