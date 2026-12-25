#include "SoapyPlutoSDR.hpp"
#include <SoapySDR/Registry.hpp>
#include <chrono>
#include <cstdlib>
#include <thread>
#ifdef HAS_LIBUSB1
#include <libusb.h>
#endif

static std::vector<SoapySDR::Kwargs> results;

// how long the search waits for the iqnet service of one device
static constexpr int FIND_TIMEOUT_MS = 1000;

/**
 * Adds a found device to the results, and a second time with the UDP transport if its FPGA can
 * stream. Programs that only offer a list, such as Gqrx, can use it that way. The entry for libiio
 * comes first: SoapySDR opens the first one that fits.
 * @param found   the arguments to open the device through libiio
 * @param host    its address, empty if it is not on the network
 * @param wanted  the arguments of the search
 */
static void add_device(const SoapySDR::Kwargs &found, const std::string &host,
                       const SoapySDR::Kwargs &wanted)
{
    results.push_back(found);

    // the caller has chosen the transport: these arguments go to the device as they are
    if (host.empty() || wanted.count("tezuka_transport") != 0 ||
        wanted.count("tezuka_udp_path") != 0)
        return;

    SoapySDR::Kwargs udp = found;
    udp["label"] = "UDP: " + udp["label"];  // in front: lists cut long names at the end
    for (const auto &result : results)
        if (result.at("label") == udp["label"])
            return;  // another backend has found it already

    NetConfig net;
    net.host = host;
    net.connect_timeout_ms = FIND_TIMEOUT_MS;
    if (wanted.count("tezuka_udp_ctrl_port") != 0)
    {
        const std::string &port = wanted.at("tezuka_udp_ctrl_port");
        net.ctrl_port = uint16_t(std::strtoul(port.c_str(), nullptr, 0));
        udp["tezuka_udp_ctrl_port"] = port;
    }
    Caps caps;
    std::string err;
    if (!query_caps(net, caps, err))
    {
        SoapySDR_logf(SOAPY_SDR_DEBUG, "no iqnet service: %s", err.c_str());
        return;
    }
    if (!caps.pl)
        return;

    udp["tezuka_transport"] = "udp";
    udp["tezuka_udp_path"] = "pl";
    if (!caps.tx)
        udp["tezuka_tx_transport"] = "iio";
    results.push_back(udp);
}

// It may be some other sensor.
static bool is_pluto(iio_context *ctx)
{
    return iio_context_find_device(ctx, "ad9361-phy") != nullptr &&
           iio_context_find_device(ctx, "cf-ad9361-lpc") != nullptr &&
           iio_context_find_device(ctx, "cf-ad9361-dds-core-lpc") != nullptr;
}

/**
 * The device at an address the caller knows. SoapySDR searches before it opens a device, with the
 * same arguments, so without this every start would wait for a search of the whole network.
 */
static void find_at(const std::string &uri, const SoapySDR::Kwargs &args)
{
    iio_context *ctx = iio_create_context_from_uri(ipv4_uri(uri).c_str());
    if (ctx == nullptr)
    {
        SoapySDR_logf(SOAPY_SDR_DEBUG, "no device at %s", uri.c_str());
        return;
    }
    if (is_pluto(ctx))
    {
        SoapySDR::Kwargs options;
        for (const char *key : {"uri", "hostname", "tezuka_format"})
            if (args.count(key) != 0)
                options[key] = args.at(key);
        options["device"] = "PlutoSDR";
        options["label"] = "PlutoSDR #0 " + host_from_uri(uri);
        add_device(options, host_from_uri(uri), args);
    }
    iio_context_destroy(ctx);
}

/**
 * The URI of a search result. A board with two network interfaces is found once on each, both
 * times under the same name, which leads to only one of them. Then the address is taken, with
 * which the description begins.
 */
static std::string found_uri(iio_context_info **info, const ssize_t n, const ssize_t index)
{
    const std::string uri = iio_context_info_get_uri(info[index]);
    ssize_t same = 0;
    for (ssize_t i = 0; i < n; i++)
        same += uri == iio_context_info_get_uri(info[i]);
    const std::string description = iio_context_info_get_description(info[index]);
    const std::string address = description.substr(0, description.find(' '));
    const bool ipv4 = address.find('.') != std::string::npos &&
                      address.find_first_not_of("0123456789.") == std::string::npos;
    return same > 1 && ipv4 && !host_from_uri(uri).empty() ? "ip:" + address : uri;
}

static std::vector<SoapySDR::Kwargs> find_PlutoSDR(const SoapySDR::Kwargs &args)
{
    results.clear();

    const std::string wanted = args.count("uri") != 0        ? args.at("uri")
                               : args.count("hostname") != 0 ? "ip:" + args.at("hostname")
                                                             : "";
    if (!host_from_uri(wanted).empty())
    {
        find_at(wanted, args);
        return results;
    }

    ssize_t ret = 0;
    iio_context *ctx = nullptr;
    iio_scan_context *scan_ctx;
    iio_context_info **info;
    SoapySDR::Kwargs options;

    // Backends can error, scan each one individually
    // The filtered "usb" backend is available starting from Libiio 0.24
    std::vector<std::string> backends = {"local", "usb=0456:b673", "ip"};
    for (std::vector<std::string>::iterator it = backends.begin(); it != backends.end(); it++)
    {

        if (*it == "usb=0456:b673")
        {
#ifdef HAS_LIBUSB1
            // Abort early if no known ADALM-Pluto USB VID:PID (0456:b673) is found,
            // that way we won't block USB access for other drivers' enumeration on Libiio before
            // 0.24.
            libusb_context *usb_ctx = nullptr;
            int r = libusb_init(&usb_ctx);
            if (r < 0)
            {
                SoapySDR_logf(SOAPY_SDR_WARNING, "libusb init error (%d)\n", r);
            }
            else
            {
                // This is what libusb_open_device_with_vid_pid(usb_ctx, 0x0456, 0xb673) does,
                // but without actually opening a device.
                struct libusb_device **devs;
                // this is cached in libusb, we won't block USB access for other drivers
                r = libusb_get_device_list(usb_ctx, &devs);
                if (r < 0)
                {
                    SoapySDR_logf(SOAPY_SDR_WARNING, "libusb get device list error (%d)\n", r);
                    continue;  // iio scan context will most likely fail too?
                }

                bool found = false;
                struct libusb_device *dev;
                size_t i = 0;
                while ((dev = devs[i++]) != NULL)
                {
                    struct libusb_device_descriptor desc;
                    // this is cached in libusb, we won't block USB access for other drivers
                    r = libusb_get_device_descriptor(dev, &desc);
                    if (r < 0)
                    {
                        break;
                    }
                    if (desc.idVendor == 0x0456 && desc.idProduct == 0xb673)
                    {
                        found = true;
                        break;
                    }
                }

                libusb_free_device_list(devs, 1);

                if (found)
                {
                    SoapySDR_logf(SOAPY_SDR_DEBUG, "ADALM-Pluto VID:PID found");
                }
                else
                {
                    SoapySDR_logf(SOAPY_SDR_DEBUG, "No ADALM-Pluto VID:PID found");
                    continue;
                }
            }
#endif
            // Defer to other drivers, prevent a race condition on USB enumeration with Libiio
            // before 0.24, the value of 500ms has not been confirmed and might be 50ms to 1s
            // possibly.
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        scan_ctx = iio_create_scan_context(it->c_str(), 0);
        if (scan_ctx == nullptr)
        {
            SoapySDR_logf(SOAPY_SDR_WARNING, "Unable to setup %s scan\n", it->c_str());
            continue;
        }

        info = nullptr;
        ret = iio_scan_context_get_info_list(scan_ctx, &info);
        if (ret < 0)
        {
            SoapySDR_logf(SOAPY_SDR_WARNING, "Unable to scan %s: %li\n", it->c_str(), (long)ret);
            iio_context_info_list_free(info);
            iio_scan_context_destroy(scan_ctx);
            continue;
        }

        if (args.count("tezuka_format") != 0)
        {
            options["tezuka_format"] =
                args.at("tezuka_format");  // CS16, CS12, CS8, AD8-B32, AD6-B32
        }

        for (ssize_t i = 0; i < ret; i++)
        {
            const std::string uri = found_uri(info, ret, i);
            // if a uri is wanted, the discovered one must match
            if (!wanted.empty() && uri != wanted)
                continue;
            ctx = iio_create_context_from_uri(ipv4_uri(uri).c_str());
            if (ctx == nullptr)
                continue;
            if (is_pluto(ctx))
            {
                options["uri"] = uri;
                options["device"] = iio_context_info_get_description(info[i]);
                options["label"] = options["device"] + " #" + std::to_string(i) + " " + uri;
                add_device(options, host_from_uri(uri), args);
            }
            iio_context_destroy(ctx);
        }
        iio_context_info_list_free(info);
        iio_scan_context_destroy(scan_ctx);
    }
    return results;
}

static SoapySDR::Device *make_PlutoSDR(const SoapySDR::Kwargs &args)
{
    return new SoapyPlutoSDR(args);
}

static SoapySDR::Registry register_plutosdr("tezuka", &find_PlutoSDR, &make_PlutoSDR,
                                            SOAPY_SDR_ABI_VERSION);
