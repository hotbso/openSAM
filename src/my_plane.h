//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2024, 2025, 2026  Holger Teutsch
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

#pragma once

#include <array>

#include "XPLMDataAccess.h"

#include "dgs/plane.h"
#include "os_plane.h"

//
// Derived class that represents the XP-pilot's plane.
// Clearly there is exactly one instance of this class.
// It is accessible through "std::unique_ptr<MyPlane> my_plane" .
//
class MyPlane : public OsPlane, public dgs::Plane {
    friend class Ui;  // for direct access to the jw_selected_ array

    XPLMDataRef plane_lat_dr_, plane_lon_dr_, plane_y_agl_dr_;

    float on_ground_ts_;
    // for teleportation detection
    double parked_x_, parked_z_;
    unsigned parked_ngen_{};

    bool auto_mode_{}, dock_requested_{}, undock_requested_{}, toggle_requested_{};

    double elevation_{};

    dgs::EqStatusVal GetPbbEqStatus() override;

  public:
    MyPlane();
    ~MyPlane() override {}

    void PlaneLoadedCb();  // called from XPLM_MSG_PLANE_LOADED handler

    // update internal state
    void Update();

    void MemorizeParkedPos() override;  // for teleportation detection
    bool CheckParkedTeleportation() override;

    OsPlane::State state() const { return state_; }

    // these next 3 are called without prior update() call -> direct read from drefs
    double lat() { return XPLMGetDatad(plane_lat_dr_); }
    double lon() { return XPLMGetDatad(plane_lon_dr_); }
    float y_agl() { return XPLMGetDataf(plane_y_agl_dr_); }
    double elevation() const { return elevation_; }

    bool with_alert_sound() override { return true; }

    // cmd and API support
    void AutoModeSet(bool auto_mode);
    bool auto_mode() const override { return auto_mode_; }

    // return concat of names of nearest jetways each as c string if newer than jw_seqno
    void GetNearestJwNames(std::string& names, int& jw_seqno) const;

    // map of doors to jetways, -1 if no jetway assigned
    void GetDoorJwMap(int* door_map) const;
    void InstallDoorJwMap(int* door_map);

    const std::vector<int>& active_jws() const { return active_jws_; }
    int nearest_jw_count() const { return static_cast<int>(nearest_jws_.size()); }

    bool call_pre_post_dock_cmd() override { return true; }

    void RequestDock();
    void RequestUndock();
    void RequestToggle();

    bool dock_requested() override;
    bool undock_requested() override;
    bool toggle_requested() override;

    // dataref accessors
    static int JwStatusAcc(void* ref);
    static int JwDoorStatusAcc(void* ref, int* values, int ofs, int n);
};

extern std::shared_ptr<MyPlane> my_plane;
