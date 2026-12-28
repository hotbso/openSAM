//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2025  Holger Teutsch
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

#include <string>
#include <vector>
#include <memory>

#include "stepper.h"

class Jetway;
struct DoorInfo;

struct JwCtrlPlaneInfo {
    int id;
    double  x, y, z;
    float psi;
    std::vector<DoorInfo>& door_info;
};

// JwCtrl
// Jetway controller is the glue between a plane and its doors and jetways.
// It has support functions to find appropriate jetways for a plane and does the animation
// by updating values for the animation datarefs in the corresponding Jetway class.

class JwCtrl {
   public:
    enum JwCtrlState {
        kParked,
        kDocked,
    };

    bool selected_{false};  // nearest jw was selected as an active jw
    int door_{};            // active JwCtrl associated with door #
    Jetway* jw_;
    JwCtrlState state_{kParked};

    // jw position in plane local coordinates, ~ 100m so float is ok
    float x_, y_, z_;
    float psi_;

    // parked position of jw
    float parked_x_, parked_z_;

    // target cabin position with corresponding dref values
    // docked_x/z is a cabin_length abeam of the door
    float docked_x_, docked_z_, docked_y_;
    float docked_rot1_, docked_rot2_, docked_rot3_, docked_extent_;
    float ap_x_, ap_z_;  // intermediate alignment point abeam docked_x/z

    void SetupForDoor(const DoorInfo& door_info);

    // convert tunnel end at (cabin_x, cabin_z) to dataref values; rot2, rot3 are optional
    void XzToSamDref(float cabin_x, float cabin_z, float& rot1, float& extent, float* rot2, float* rot3);

    // check wether the target docking position and orientation of the jetway satisfies all constraints
    bool CheckConstraints() const noexcept;

    //
    // animation
    //
   private:
    int plane_id_;   // for logging

    std::unique_ptr<Stepper> anim_cr_;
    // the current position of the cabin, may be slightly different from the target docking position
    float cabin_x_, cabin_z_;

    void Rotate1Extend(double cabin_x, double cabin_z);

    // rotation 2/3 to angle, return true when done
    bool Rotate2(float rot2, float dt);
    bool Rotate3(float rot3, float dt);

    bool RotateWheelBase(float wb_rot, float dt);

    void AnimateWheels(float wb_rot, float ds);

    Stepper DockAnimation(float start_ts, bool with_sound);
    Stepper UndockAnimation(float start_ts, bool with_sound);

   public:
    JwCtrl(Jetway* jw, const JwCtrlPlaneInfo& plane_info);
    JwCtrl(const JwCtrl&) = delete;
    JwCtrl(JwCtrl&&) noexcept = default;
    JwCtrl& operator=(const JwCtrl&) = delete;
    JwCtrl& operator=(JwCtrl&&) noexcept = default;

    ~JwCtrl();

    // find nearest jetways, order by z (= door number, hopefully)
    static int FindNearestJetways(const JwCtrlPlaneInfo& plane_info, std::vector<JwCtrl>& nearest_jws);
    friend bool operator<(const JwCtrl&, const JwCtrl&) noexcept;   // compare for FindNearestJetways

    // check whether 'this' njw extended would crash into parked njw2
    bool CollisionCheck(const JwCtrl& njw2);

    // setup for operation...
    void SetupDockUndock(float start_ts, bool with_sound, bool undocking = false);

    // ... and drive jetway, return true when done
    bool DriveJw();

    void UnlockJw() noexcept;           // unlock the jetway controlled by this controller
    void ResetJw();                     // reset the jetway controlled by this controller to the initial position
    const std::string& name() const noexcept;  // name of jetway controlled by this controller

    // static initialization hooks, call once
    static void Init();       // registers dref accessors
};
