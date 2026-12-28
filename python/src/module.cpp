/** @file module.cpp
 * @brief Entry point of the gatekeeper_client._native extension module.
 */

#include "bindings.h"

NB_MODULE(_native, module) {
    module.doc() = "Native half of gatekeeper_client. Import gatekeeper_client instead.";
    gatekeeper::python::bind_decoders(module);
    gatekeeper::python::bind_clients(module);
}
