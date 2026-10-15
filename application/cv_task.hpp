#pragma once

#include "cv_ar.hpp"

namespace Modules
{

void StartCVTask();

bool GetCVResult(CVData& result);

void ResetCVResult();
}