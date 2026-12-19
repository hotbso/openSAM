//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2026  Holger Teutsch
//
//    This library is free software; you can redistribute it and/or
//    modify it under the terms of the GNU Lesser General Public
//    License as published by the Free Software Foundation; either
//    version 2.1 of the License, or (at your option) any later version.
//
//    This library is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//    Lesser General Public License for more details.
//
//    You should have received a copy of the GNU Lesser General Public
//    License along with this library; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301
//    USA
//

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include "XPLMDataAccess.h"

#include "opensam.h"
#include "api.h"
#include "os_airport.h"
#include "autodgs_airport.h"
#include "jwctrl.h"
#include "my_plane.h"
#include "log_msg.h"

namespace api {

static std::string jw_names;
static int jw_names_seqno{};

static int GetJwMode([[maybe_unused]] void* ref) { return my_plane->auto_mode() ? 1 : 0; }

static void SetJwMode([[maybe_unused]] void* ref, int value) {
    if (value != 0 && value != 1) {
        LogMsg("API: trying to set invalid jetway mode {}, ignored", value);
        return;
    }

    my_plane->AutoModeSet(value == 1);
}

static int GetJwState([[maybe_unused]] void* ref) { return my_plane->state(); }

static int GetDoorCount([[maybe_unused]] void* ref) { return static_cast<int>(my_plane->door_info_.size()); }

static int GetJwCount([[maybe_unused]] void* ref) {
    auto state = my_plane->state();
    if (state != OsPlane::kSelectJws && state != OsPlane::kCanDock)
        return 0;

    return my_plane->nearest_jw_count();
}

static int GetJwNamesData([[maybe_unused]] void* ref, void* values, int offset, int max_length) {
    my_plane->GetNearestJwNames(jw_names, jw_names_seqno);
    if (values == nullptr)
        return static_cast<int>(jw_names.size());

    if (offset != 0 || max_length < static_cast<int>(jw_names.size()))  // not sensible to request a partial map
        return 0;

    std::memcpy(values, jw_names.data(), jw_names.size());
    return static_cast<int>(jw_names.size());
}

static int GetDoorJwMap([[maybe_unused]] void* ref, int* values, int offset, int max) {
    int n_door = my_plane->door_info_.size();
    if (values == nullptr)
        return n_door;

    if (offset != 0 || max < n_door)  // not sensible to request a partial map
        return 0;

    my_plane->GetDoorJwMap(values);
    return n_door;
}

static void SetDoorJwMap([[maybe_unused]] void* ref, int* values, int offset, int count) {
    int n_door = my_plane->door_info_.size();
    if (offset != 0 || count < n_door) {
        LogMsg("SetDoorJwMap only supports a full update: ofs: {} or count: {}, n_door: {}", offset, count, n_door);
        return;
    }

    my_plane->InstallDoorJwMap(values);
}

static int GetSelectedStandData([[maybe_unused]] void* ref, void* values, int offset, int max_length) {
    const dgs::Airport *airport;
    if (adgs_arpt)
        airport = adgs_arpt.get();
    else if (os_arpt)
        airport = os_arpt.get();
    else
        return 0;

    int idx = airport->selected_stand();
    if (idx < 0)
        return 0;

    const dgs::Stand& stand = airport->stand(idx);
    const std::string& selected_stand = stand.name();

    int len = static_cast<int>(selected_stand.size());
    if (values == nullptr)
        return len;

    len -= offset;

    if (offset < 0 || len <= 0)
        return 0;

    len = std::min(len, max_length);
    std::memcpy(values, selected_stand.data() + offset, len);
    return len;
}

#define IMPL_ADGS_API 0 // let's see whether this is still in use
// TODO: it's an incomplete copy over from AutoDGS and should be fixed or removed completely including
// the logic tied to variable "operation_mode"

#if IMPL_ADGS_API
//--------------------------------------------------------------------------------------------------------------------
// Legacy AutoDGS api
enum {
    kApiOperationMode,
    kApiOnGround,
};

static int AdgsApiGetInt(void* ref) {
    switch ((uint64_t)ref) {
        case kApiOperationMode:
            return operation_mode;
        case kApiOnGround:
            return my_plane->on_ground() ? 1 : 0;
    }

    return 0;
}

static void AdgsApiSetInt(void* ref, int val) {
    switch ((uint64_t)ref) {
        case kApiOperationMode:;  // required by some gcc versions
            OperationMode mode = static_cast<OperationMode>(val);
            if (mode != kAuto && mode != kManual) {
                LogMsg("API: trying to set invalid operation_mode {}, ignored", val);
                return;
            }

            if (mode == operation_mode)  // Lua hammers writeable drefs in a frame loop
                return;

            LogMsg("API: operation_mode set to {}", opmode_str[mode]);
            operation_mode = mode;
            break;
    }
}

#endif

//--------------------------------------------------------------------------------------------------------------------
bool Initialize() {
    XPLMRegisterDataAccessor("opensam/api/jw/mode", xplmType_Int, 1, GetJwMode, SetJwMode, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, NULL, NULL);
    XPLMRegisterDataAccessor("opensam/api/jw/state", xplmType_Int, 0, GetJwState, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, NULL, NULL);

    XPLMRegisterDataAccessor("opensam/api/jw/n_door", xplmType_Int, 0, GetDoorCount, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, NULL, NULL);

    XPLMRegisterDataAccessor("opensam/api/jw/n_jws", xplmType_Int, 0, GetJwCount, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, NULL, NULL);

    XPLMRegisterDataAccessor("opensam/api/jw/jw_names", xplmType_Data, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, GetJwNamesData, NULL, NULL, NULL);

    XPLMRegisterDataAccessor("opensam/api/jw/door_jw_map", xplmType_IntArray, 1, NULL, NULL, NULL, NULL, NULL, NULL,
                             GetDoorJwMap, SetDoorJwMap, NULL, NULL, NULL, NULL, NULL, NULL);

    XPLMRegisterDataAccessor("opensam/api/selected_stand", xplmType_Data, 0, NULL, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, GetSelectedStandData, NULL, NULL, NULL);

#if IMPL_ADGS_API
    XPLMRegisterDataAccessor("AutoDGS/operation_mode", xplmType_Int, 1, AdgsApiGetInt, AdgsApiSetInt, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, NULL, NULL, (void*)kApiOperationMode,
                             (void*)kApiOperationMode);

    XPLMRegisterDataAccessor("AutoDGS/on_ground", xplmType_Int, 0, AdgsApiGetInt, NULL, NULL, NULL, NULL, NULL, NULL,
                             NULL, NULL, NULL, NULL, NULL, (void*)kApiOnGround, NULL);
#endif

    LogMsg("api datarefs registered");
    return true;
}

}  // namespace api
