//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2006-2013 Jonathan Harris
//    Copyright (C) 2023-2026 Holger Teutsch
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

#include <cassert>
#include <cstdio>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <map>
#include <algorithm>
#include <numbers>

#include "XPLMGraphics.h"

#include "opensam.h"
#include "autodgs_airport.h"
#include "simbrief.h"

#include "dgs/dgs.h"
#include "dgs/plane.h"

#include "log_msg.h"

static constexpr float kD2R = std::numbers::pi/180.0;

static constexpr float kVdgsDefaultDist = 20.0;  // m
static constexpr float kMarshallerDefaultDist = 25.0;
static constexpr float kVdgsT2DefaultHeight = 5.0;  // m AGL
static constexpr float kVdgsXDefaultHeight = 4.5;   // m AGL
static constexpr float kStairsHeight = 2.32f;       // m AGL, must match marshaller_high.agp

static constexpr float kDgsMinDist = 8.0;
static constexpr float kDgsMaxDist = 30.0;
static constexpr float kDgsMoveDeltaMin = 1.0;  // min/max for 'move closer' cmd
static constexpr float kDgsMoveDeltaMax = 3.0;

static bool marshaller_pe_dist_updated;  // according to pilot's eye AGL
static float marshaller_pe_dist = kMarshallerDefaultDist;

std::unique_ptr<AdgsAirport> adgs_arpt;

OperationMode operation_mode = kAuto;
const char* const opmode_str[] = { "Automatic", "Manual" };

AdgsStand::AdgsStand(const dgs::AptStand& as, const std::string& arpt_icao, float elevation, DgsType dgs_type,
                     float dgs_dist, float dgs_height, float dgs_left_right, bool pole)
    : dgs::Stand(as, arpt_icao, elevation) {
    marshaller_max_dist_ = kDgsMaxDist;

    dgs_dist_ = dgs_dist;
    dgs_height_ = dgs_height;
    dgs_left_right_ = dgs_left_right;
    dgs_pole_ = pole;
    CalcDgsPosition();

    dgs_type_ = AdgsStand::kUndefined;  // invalidate to ensure that SetDgsType's code does something
    SetDgsType(dgs_type, pole);
    assert(dgs_);

    // don't use dgs_height_ here, as it may have been overwritten by SetDgsType by applying various defauilt values
    dgs_->SetPos(drawinfo_, dgs_height);

    // LogMsg("AdgsStand '{}', is_wet: {}, type: {}, dgs_dist: {:0.1f} constructed", name(), is_wet_ ? 1 : 0,
    //     (int)dgs_type_, dgs_dist_);
}

AdgsStand::~AdgsStand() {
    // LogMsg("AdgsStand '{}' destructed", name());
}

void AdgsStand::SetDgsType(DgsType dgs_type, bool pole) {
    LogMsg("AdgsStand::SetDgsType: AdgsStand '{}', type: {}, new_type: {}, pole: {}", name(), dgs_type_, dgs_type, pole);

    if (dgs_type == kDgsAutomatic) {
        if (as_.has_xp12_jw) {
            dgs_type = kDefaultVDGS;
            pole = true;
        } else {
            dgs_type = kMarshaller;
            pole = false;
        }
    }

    if (dgs_type_ == dgs_type && dgs_pole_ == pole)
        return;

    bool was_marshaller = (dgs_type_ == kMarshaller);

    dgs_type_ = dgs_type;
    dgs_pole_ = pole;

    dgs_ = nullptr;  // destroy old DGS instance

    if (dgs_type_ == kDgsNone)
        dgs_ = dgs::CreateNoneDgs(name());
    else if (dgs_type_ == kMarshaller) {
        // The Marshaller is tricky as it does not have a static model.
        // If the placement position is > 2.0m it automatically adds stairs below.
        dgs_height_ = dgs_pole_ ? kStairsHeight : 0.0f;
        dgs_ = dgs::CreateMarshaller(name());
    } else if (dgs_type_ == kDefaultVDGS) {
        if (prefs.default_vdgs_type == kVdgsSafedock_T2_24) {
            dgs_height_ = kVdgsT2DefaultHeight;
            dgs_ = dgs::CreateSafedock_T2_24(name(), arpt_icao_, /* display_only */ false, /* pole */ true);
        } else {
            dgs_height_ = kVdgsXDefaultHeight;
            dgs_ = dgs::CreateSafedock_X(name(), arpt_icao_, /* display_only */ false, /* pole */ true);
        }
    } else if (dgs_type_ == kVdgsSafedock_T2_24) {
        if (was_marshaller)
            dgs_height_ = kVdgsT2DefaultHeight;
        dgs_ = dgs::CreateSafedock_T2_24(name(), arpt_icao_, /* display_only */ false, pole);
    } else if (dgs_type_ == kVdgsSafedock_X) {
        if (was_marshaller)
            dgs_height_ = kVdgsXDefaultHeight;
        dgs_ = dgs::CreateSafedock_X(name(), arpt_icao_,  /* display_only */ false, pole);
    } else
       assert(!"AdgsStand::SetDgsType: unknown type");

    CalcDgsPosition();

    SetIdle();
    // load position into DGS and force rendering
    LogMsg("AdgsStand::SetDgsType: AdgsStand '{}', type: {}, dgs_height: {:0.1f}, dgs_dist: {:0.1f}, dgs_left_right: {:0.1f}, pole: {}",
           name(), dgs_type_, dgs_height_, dgs_dist_, dgs_left_right_, dgs_pole_);
    dgs_->SetPos(drawinfo_, dgs_height_);
    dgs_->UpdateInstance();
}

// tactical command to cycle between Marshaller and default VDGS during arrival
void AdgsStand::CycleDgsType() {
    DgsType new_dgs_type = (dgs_type_ == kMarshaller ? kDefaultVDGS : kMarshaller);
    SetDgsType(new_dgs_type, new_dgs_type == kDefaultVDGS);
}

// compute the DGS position
void AdgsStand::CalcDgsPosition() {
    XPLMProbeInfo_t probeinfo;
    probeinfo.structSize = sizeof(XPLMProbeInfo_t);

    if (dgs_type_ == kMarshaller) {
        if (!marshaller_pe_dist_updated) {
            // determine marshaller_dist_default depending on pilot eye height agl
            if (dgs::plane->pe_y_0_valid) {
                float plane_x = XPLMGetDataf(plane_x_dr);
                float plane_y = XPLMGetDataf(plane_y_dr);
                float plane_z = XPLMGetDataf(plane_z_dr);

                // get terrain y below plane y

                if (xplm_ProbeHitTerrain != XPLMProbeTerrainXYZ(probe_ref, plane_x, plane_y, plane_z, &probeinfo))
                    throw std::runtime_error("XPLMProbeTerrainXYZ failed");

                // pilot eye above agl
                float pe_agl = plane_y - probeinfo.locationY + dgs::plane->pe_y_0;

                // 4.3 ~ 1 / tan(13°) -> 13° down look
                marshaller_pe_dist = std::max(kDgsMinDist, std::min(4.3f * pe_agl, kDgsMaxDist));
                marshaller_pe_dist_updated = true;
                LogMsg("setting Marshaller PE distance, pe_agl: {:.2}, dist: {:0.1f}", pe_agl, marshaller_pe_dist);
            }
        }

        dgs_dist_ = std::min(marshaller_pe_dist, dgs_dist_);
    }

    // add stand relative vector (dgs_left_right, -dgs_dist) to pos in local frame
    float x = x_  + cos_hdgt_ * dgs_left_right_ + -sin_hdgt_ * (-dgs_dist_);
    float z = z_  + sin_hdgt_ * dgs_left_right_ +  cos_hdgt_ * (-dgs_dist_);

    if (xplm_ProbeHitTerrain != XPLMProbeTerrainXYZ(probe_ref, x, y_, z, &probeinfo))
        throw std::runtime_error("XPLMProbeTerrainXYZ 2 failed");

    double lat, lon, elevation;
    XPLMLocalToWorld(probeinfo.locationX, probeinfo.locationY, probeinfo.locationZ, &lat, &lon, &elevation);

    float turn = 0.75f * std::atan2(dgs_left_right_, dgs_dist_) / kD2R;  // turn of DGS relative to stand centerline
    SetDgsPosition(lat, lon, elevation, probeinfo.locationX, probeinfo.locationY, probeinfo.locationZ, as_.hdgt + turn);

    // may be called during initialization before the DGS instance is created, hence the check
    if (dgs_)
        dgs_->SetPos(drawinfo_, dgs_height_);
}

void AdgsStand::DgsMoveCloser() {
    float delta = std::clamp(0.1f * dgs_dist_, kDgsMoveDeltaMin, kDgsMoveDeltaMax);
    dgs_dist_ -= delta;
    if (dgs_dist_ < kDgsMinDist)  // wrap around
        dgs_dist_ = kDgsMaxDist;
    marshaller_max_dist_ = dgs_dist_;
    CalcDgsPosition();
    LogMsg("stand' '{}', new dgs_dist: {:0.1f}", name(), dgs_dist_);
}

void AdgsStand::SetDistHeightLr(float dgs_dist, float dgs_height, float dgs_left_right) {
    if (std::abs(dgs_dist - dgs_dist_) < 0.05f && std::abs(dgs_height - dgs_height_) < 0.05f && std::abs(dgs_left_right - dgs_left_right_) < 0.05f)
        return;

    dgs_dist_ = dgs_dist;
    dgs_height_ = dgs_height;
    dgs_left_right_ = dgs_left_right;
    marshaller_max_dist_ = dgs_dist_;
    CalcDgsPosition();
    LogMsg("stand' '{}', new dgs_dist: {:0.1f}, new dgs_height: {:0.1f}, new dgs_left_right: {:0.1f}", name(), dgs_dist_, dgs_height_, dgs_left_right_);
}

//--------------------- AdgsAirport --------------------------------------------------------------

struct DgsCfg {
    AdgsStand::DgsType dgs_type;
    float dgs_dist;
    float dgs_height = 5.0f;  // height of dgs (AGL) (only relevant for VDGS)
    float dgs_left_right = 0.0f;  // left/right lateral offset of the DGS from the stand centerline, in m (positive = right)
    bool pole = true;  // whether the DGS is on a pole or not (for VDGS only)
};

using DgsCfgMap = std::unordered_map<std::string, DgsCfg>;  // stand_name -> cfg

void LoadCfg(const std::string& pathname, DgsCfgMap& cfg);

AdgsAirport::AdgsAirport(const dgs::AptAirport& apt_airport, AdgsStand::DgsType default_dgs_type) : dgs::Airport(apt_airport) {
    float arpt_elevation = XPLMGetDatad(plane_elevation_dr);  // best guess
    LogMsg("Airport '{}', elevation from plane: {:0.1f}", name_, arpt_elevation);

    DgsCfgMap cfg;
    LoadCfg(user_cfg_dir + name() + ".cfg", cfg);
    if (cfg.empty())
        LoadCfg(sys_cfg_dir + name() + ".cfg", cfg);

    for (auto const& as : apt_airport.stands_) {
        AdgsStand::DgsType dgs_type = default_dgs_type;
        float dgs_dist;
        bool pole;
        float dgs_height;

        const bool vdgs = (default_dgs_type == AdgsStand::kDgsAutomatic) ? as.has_xp12_jw : false;
        if (vdgs) {
            dgs_dist = kVdgsDefaultDist;
            dgs_height = (dgs_type == AdgsStand::kVdgsSafedock_T2_24) ? kVdgsT2DefaultHeight : kVdgsXDefaultHeight;
            pole = true;
        } else {
            dgs_dist = kMarshallerDefaultDist;
            dgs_height = 0.0f;
            pole = false;
        }

        float dgs_left_right = 0.0f;  // default for VDGS

        // override with user defined config
        if (const auto it = cfg.find(as.name); it != cfg.end()) {
            const DgsCfg& c = it->second;
            dgs_type = c.dgs_type;
            dgs_dist = c.dgs_dist;
            dgs_height = c.dgs_height;
            dgs_left_right = c.dgs_left_right;
            pole = c.pole;
            LogMsg("found in config '{}', {}, {:0.1f}, {:0.1f}, {:0.1f}, {}", as.name, dgs_type, dgs_dist, dgs_height, dgs_left_right, pole);
        }

        stands_.emplace_back(std::make_unique<AdgsStand>(as, name_, arpt_elevation, dgs_type, dgs_dist, dgs_height, dgs_left_right, pole));
    }

    if (dgs::ofp_destination == name_) {
        LogMsg("Now on the OFP destination '{}', looking for arrival stand {}", dgs::ofp_destination, dgs::ofp_arrival_stand);
        for (int i = 0; i < (int)stands_.size(); i++) {
            if (stands_[i]->name() == dgs::ofp_arrival_stand) {
                selected_stand_ = i;
                LogMsg("found");
                break;
            }
        }

        if (selected_stand_ == -1)
            LogMsg("Arrival stand '{}' from OFP not found", dgs::ofp_arrival_stand);
    }
}

AdgsAirport::~AdgsAirport() {
    FlushUserCfg();
    LogMsg("AdgsAirport '{}' destructed", name());
}

void LoadCfg(const std::string& pathname, DgsCfgMap& cfg) {
    std::ifstream f(pathname);
    if (f.is_open()) {
        LogMsg("Loading config from '{}'", pathname);

        std::string line;
        bool first_line = true;
        int version = 1;

        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#' || line[0] == '\r')
                continue;

            if (line.back() == '\r')
                line.pop_back();

            if (first_line) {
                first_line = false;
                if (line.starts_with("VERSION=")) {
                    line.erase(0, 8);
                    version = std::stoi(line);
                    LogMsg("version detected: '{}'", version);
                    continue;
                }
            }

            if (version == 1) {
                // VERSION=1
                // # type, dgs_dist, stand_name
                // # type = M or V, dgs_dist = dist from parking pos in m
                // V,  15.0, 1
                // V,  15.0, 10

                int ofs;
                float dgs_dist;
                char type;
                int n = sscanf(line.c_str(), "%c,%f, %n", &type, &dgs_dist, &ofs);
                if (n != 2 || ofs >= (int)line.size()  // distrust user input
                    || !(type == 'V' || type == 'M') || dgs_dist < kDgsMinDist || dgs_dist > kDgsMaxDist) {
                    LogMsg("invalid line: '{}' {}", line, n);
                    continue;
                }

                DgsCfg c;
                c.dgs_type = (type == 'M' ? AdgsStand::kMarshaller : AdgsStand::kDefaultVDGS);
                c.dgs_dist = dgs_dist;
                if (type == 'M') {
                    c.dgs_height = 0.0f;  // default for Marshaller
                    c.pole = false;
                }
                cfg[line.substr(ofs)] = c;
            } else if (version == 2) {
                // VERSION=2
                // # type, dgs_dist, height, lr_ofset, has_pole, stand_name
                // # type = M: Marshaller, V: default VDGS, 2: Safedock-T2, X: Safedock-X
                // # dgs_dist = dist from parking pos in m
                // # height = height of dgs (AGL)
                // # lr_ofset = left/right offset from centerline
                // # has_pole = whether the DGS has a pole (or stairs for Marshaller)
                // V,  14.1,   4.5,   0.0, 1, 3
                // V,  39.3,   4.9,   0.0, 1, 4
                // M,  20.9,   5.0,   0.0, 0, 41

                int ofs, pole;
                float dgs_dist, dgs_height, dgs_left_right;
                char type;
                int n = sscanf(line.c_str(), "%c,%f,%f,%f,%d, %n", &type, &dgs_dist, &dgs_height, &dgs_left_right, &pole, &ofs);
                if (n != 5 || ofs >= (int)line.size() || dgs_height < 0.0f || dgs_height > 20.0f || dgs_left_right < -5.0f || dgs_left_right > 5.0f) { // distrust user input
                    LogMsg("invalid line: '{}' {}", line, n);
                    continue;
                }

                DgsCfg c;

                if (type == 'N')
                    c.dgs_type = AdgsStand::kDgsNone;
                else if (type == 'M')
                    c.dgs_type = AdgsStand::kMarshaller;
                else if (type == 'V')
                    c.dgs_type = AdgsStand::kDefaultVDGS;
                else if (type == '2')
                    c.dgs_type = AdgsStand::kVdgsSafedock_T2_24;
                else if (type == 'X')
                    c.dgs_type = AdgsStand::kVdgsSafedock_X;
                else {
                    LogMsg("invalid line: '{}' {}", line, n);
                    continue;
                }

                c.dgs_dist = dgs_dist;
                c.dgs_height = dgs_height;
                c.dgs_left_right = dgs_left_right;
                c.pole = (pole != 0);
                cfg[line.substr(ofs)] = c;
                LogMsg("found in config '{}', {}, {:0.1f}, {:0.1f}, {:0.1f}, {}, {}", line.substr(ofs), c.dgs_type, c.dgs_dist, c.dgs_height, c.dgs_left_right, pole, c.pole);
             } else {
                LogMsg("unsupported version: '{}'", version);
                break;
            }
        }
    }
}

void AdgsAirport::FlushUserCfg() {
    if (!user_cfg_changed_)
        return;

    std::string fn = user_cfg_dir + name() + ".cfg";
    std::ofstream f(fn);
    if (!f.is_open()) {
        LogMsg("Can't create '{}'", fn);
        return;
    }

    // The apt.dat spec demands that the stand names must be unique but usually they are not.
    // Hence we build an ordered map first and write that out.
    // Last entry wins.
    std::map<std::string, std::string> cfg;
    for (int i = 0; i < (int)stands_.size(); i++) {
        auto p = GetStandParams(i);
        char line[200];
        char type;
        if (p.dgs_type == AdgsStand::kDgsNone)
            type = 'N';
        else if (p.dgs_type == AdgsStand::kMarshaller)
            type = 'M';
        else if (p.dgs_type == AdgsStand::kDefaultVDGS)
            type = 'V';
        else if (p.dgs_type == AdgsStand::kVdgsSafedock_T2_24)
            type = '2';
        else if (p.dgs_type == AdgsStand::kVdgsSafedock_X)
            type = 'X';
        else
            type = '?';

        snprintf(line, sizeof(line), "%c, %5.1f, %5.1f, %5.1f, %d, %s\n", type, p.dgs_dist, p.dgs_height,
                 p.dgs_left_right, p.pole, p.name.c_str());
        cfg[p.name] = line;
    }

    f << "VERSION=2\n"
         "# type, dgs_dist, height, lr_ofset, has_pole, stand_name\n"
         "# type = N: None, M: Marshaller, V: default VDGS, 2: Safedock-T2, X: Safedock-X\n"
         "# dgs_dist = dist from parking pos in m\n"
         "# height = height of dgs (AGL) (only relevant for VDGS)\n"
         "# lr_ofset = left/right offset from centerline\n"
         "# has_pole = whether the DGS has a pole (or stairs for Marshaller)\n";

    for (auto const& kv : cfg)
        f << kv.second;

    LogMsg("cfg written to '{}'", fn);
}

AdgsStandParams AdgsAirport::GetStandParams(int idx) const {
    assert(0 <= idx && idx < (int)stands_.size());
    const AdgsStand& s = *static_cast<AdgsStand*>(stands_[idx].get());
    AdgsStandParams p;

    p.idx = idx;
    p.name = s.name();
    p.dgs_type = s.dgs_type_;
    p.dgs_dist = s.dgs_dist_;
    p.dgs_height = s.dgs_height_;
    p.dgs_left_right = s.dgs_left_right_;
    p.pole = s.dgs_pole_;
    p.has_xp12_jw = s.has_xp12_jw();
    p.size_code_letter = s.size_code_letter();
    return p;
}

void AdgsAirport::SetDgsDistance(int idx, float distance) {
    assert(0 <= idx && idx < (int)stands_.size());
    AdgsStand& s = *static_cast<AdgsStand*>(stands_[idx].get());
    s.SetDistHeightLr(distance, s.dgs_height_, s.dgs_left_right_);
    user_cfg_changed_ = true;
}

void AdgsAirport::SetDgsHeight(int idx, float height) {
    assert(0 <= idx && idx < (int)stands_.size());
    AdgsStand& s = *static_cast<AdgsStand*>(stands_[idx].get());
    s.SetDistHeightLr(s.dgs_dist_, height, s.dgs_left_right_);
    user_cfg_changed_ = true;
}

void AdgsAirport::SetDgsLeftRight(int idx, float left_right) {
    assert(0 <= idx && idx < (int)stands_.size());
    AdgsStand& s = *static_cast<AdgsStand*>(stands_[idx].get());
    s.SetDistHeightLr(s.dgs_dist_, s.dgs_height_, left_right);
    user_cfg_changed_ = true;
}

void AdgsAirport::SetDgsType(int idx, AdgsStand::DgsType dgs_type, bool pole) {
    assert(0 <= idx && idx < (int)stands_.size());
    AdgsStand& s = *static_cast<AdgsStand*>(stands_[idx].get());
    s.SetDgsType(dgs_type, pole);

    if (dgs_type == AdgsStand::kMarshaller && editor_mode_)
        s.dgs_->SetMode(dgs::kArrival);

    user_cfg_changed_ = true;
}

void AdgsAirport::DgsMoveCloser() {
    if (active_stand_ >= 0) {
        static_cast<AdgsStand*>(stands_[active_stand_].get())->DgsMoveCloser();
        user_cfg_changed_ = true;
    }
}

void AdgsAirport::SetDgsType(AdgsStand::DgsType dgs_type) {
    if (active_stand_ >= 0) {
        static_cast<AdgsStand*>(stands_[active_stand_].get())->SetDgsType(dgs_type, dgs_type != AdgsStand::kMarshaller);
        user_cfg_changed_ = true;
    }
}

void AdgsAirport::Reset() {
    FlushUserCfg();
    dgs::Airport::ResetState(kIdle);

    marshaller_pe_dist_updated = false;
    marshaller_pe_dist = kMarshallerDefaultDist;
}

void AdgsAirport::CycleDgsType() {
    if (active_stand_ >= 0) {
        static_cast<AdgsStand*>(stands_[active_stand_].get())->CycleDgsType();
        user_cfg_changed_ = true;
    }
}

bool AdgsAirport::auto_post_parkbrake() const noexcept {
    return operation_mode == kAuto && !dgs::plane->dont_connect_jetway_;
}

void AdgsAirport::ConnectJetway() {
    LogMsg("toggling jetway command");
    XPLMCommandOnce(toggle_jetway_cmdr);
}

void AdgsAirport::SetEditorMode(bool on_off) {
    if (editor_mode_ == on_off)
        return;

    editor_mode_ = on_off;
    LogMsg("editor mode {}", on_off ? "enabled" : "disabled");

    if (editor_mode_) {
        // Set Marshallers to Arrival mode to make them visible in the editor.
        for (int i = 0; i < (int)stands_.size(); i++) {
            auto s = static_cast<AdgsStand*>(stands_[i].get());
            if (s->dgs_type_ == AdgsStand::kMarshaller && s->dgs_)
                s->dgs_->SetMode(dgs::kArrival);
        }
    } else
        Reset();    // the whole airport
}

//--------------------- Filtering --------------------------------------------------------------

AdgsFilterResult::AdgsFilterResult() : dgs_type(AdgsStand::kDgsAutomatic) {}

namespace {

bool GlobMatch(const char* p, const char* s) {
    const char* star = nullptr;
    const char* star_s = nullptr;

    while (*s) {
        if (*p == '*') {
            star = p++;
            star_s = s;
        } else if (*p == '?' || *p == *s) {
            p++;
            s++;
        } else if (star) {
            p = star + 1;
            s = ++star_s;
        } else
            return false;
    }

    while (*p == '*')
        p++;
    return *p == '\0';
}

std::string Trim(const std::string& s) {
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos)
        return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

struct Section {
    std::string pattern;
    bool has_wildcard;
    int specificity;
    AdgsFilterResult res;
};


std::vector<Section> sections;
}  // namespace

void ParseAdgsFilterConfig(const std::string& pathname) {
    std::ifstream f(pathname);
    if (!f.is_open())
        return;

    std::string line;
    int line_no = 0;

    while (std::getline(f, line)) {
        line_no++;
        if (auto pos = line.find('#'); pos != std::string::npos)
            line.erase(pos);

        line = Trim(line);
        if (line.empty())
            continue;

        if (line[0] == '[') {
            auto close = line.find(']');
            if (close == std::string::npos) {
                LogMsg("{}:{}: missing ']'", pathname, line_no);
                continue;
            }

            Section sec;
            sec.pattern = Trim(line.substr(1, close - 1));
            sec.has_wildcard = sec.pattern.find_first_of("*?") != std::string::npos;
            sec.specificity = (int)std::count_if(sec.pattern.begin(), sec.pattern.end(),
                                                 [](char c) { return c != '*' && c != '?'; });
            sections.push_back(std::move(sec));
            continue;
        }

        if (sections.empty()) {
            LogMsg("{}:{}: keyword outside of section ignored: '{}'", pathname, line_no, line);
            continue;
        }

        std::istringstream iss(line);
        std::string kw;
        iss >> kw;
        AdgsFilterResult& r = sections.back().res;

        if (kw == "disabled")
            r.enabled = false;
        else if (kw == "enabled")
            r.enabled = true;
        else if (kw == "dgs") {
            std::string arg;
            iss >> arg;
            if (arg == "marshaller")
                r.dgs_type = AdgsStand::kMarshaller;
            else if (arg == "default")
                r.dgs_type = AdgsStand::kDgsAutomatic;
            else
                LogMsg("{}:{}: invalid dgs argument '{}'", pathname, line_no, arg);
        } else
            LogMsg("{}:{}: unknown keyword '{}'", pathname, line_no, kw);
    }

    return;
}

AdgsFilterResult FilterAdgsAirport(const std::string& icao) {
    // explicit ICAO wins over glob, among globs the most specific, ties go to the first
    const Section* best = nullptr;

    for (const auto& sec : sections) {
        if (!GlobMatch(sec.pattern.c_str(), icao.c_str()))
            continue;

        if (!sec.has_wildcard) {
            best = &sec;
            break;
        }

        if (best == nullptr || sec.specificity > best->specificity)
            best = &sec;
    }

    if (best == nullptr)
        return {};

    LogMsg("autodgs filter for '{}' matched [{}]: enabled: {}, dgs_type: {}", icao, best->pattern,
           best->res.enabled, best->res.dgs_type);
    return best->res;
}
