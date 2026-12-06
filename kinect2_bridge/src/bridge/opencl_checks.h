// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <CL/opencl.hpp>

#include <stdexcept>
#include <string>

inline void checkCl(cl_int status, const char *operation)
{
  if(status != CL_SUCCESS)
    throw std::runtime_error(std::string(operation) + " failed with OpenCL status " + std::to_string(status));
}
