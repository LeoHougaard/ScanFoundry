// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#define SF_NAME "ScanFoundry"
#define SF_EXECUTABLE "ScanFoundry.exe"
#define SF_STRING_INNER(value) #value
#define SF_STRING(value) SF_STRING_INNER(value)
#define SF_BUILD SF_STRING(SF_YEAR) "." SF_STRING(SF_MONTH) "." SF_STRING(SF_DAY) "." SF_STRING(SF_TIME)
