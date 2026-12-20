// SPDX-License-Identifier: MIT
#include "iio_api.hpp"

#ifdef HAS_AD9361_IIO
#include <ad9361.h>
#endif
#include <iio.h>

namespace iqnet
{

const IioApi *iio_api(std::string &)
{
    static const IioApi api = [] {
        IioApi a;
#define X(ret, name, args) a.name = &iio_##name;  // the compiler checks the signatures here
        IQNET_IIO_FUNCTIONS(X)
#undef X
#ifdef HAS_AD9361_IIO
        a.ad9361_set_bb_rate = &::ad9361_set_bb_rate;
#endif
        return a;
    }();
    return &api;
}

}  // namespace iqnet
