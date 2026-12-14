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

#include <cassert>
#include "opensam.h"
#include "os_plane.h"
#include "log_msg.h"

int OsPlane::id_base_;

static const float kAnimInterval = -1;  // s for debugging or -1 for frame loop

const char* const OsPlane::state_str_[] = {"DISABLED", "IDLE",   "PARKED",    "SELECT_JWS", "CAN_DOCK",
                                        "DOCKING",  "DOCKED", "UNDOCKING", "CANT_DOCK"};

OsPlane::~OsPlane() {
    LogMsgDebug("pid={:03}, Plane destructor, state: {}, active_jws: {}", id_, state_str_[state_], active_jws_.size());
    if (kIdle <= state_) {
        for (int ajw_idx : active_jws_)
            nearest_jws_[ajw_idx].ResetJw();
    }

    LogMsgDebug("pid={:03}, Plane destructor finished", id_);
}

// auto select active jetways
void OsPlane::AutoSelectJws() {
    if (door_info_.empty())
        return;

    unsigned i_door = 0;
    unsigned i_jw = 0;
    while (i_jw < nearest_jws_.size()) {
        // tentative assignment
        nearest_jws_[i_jw].SetupForDoor(door_info_[i_door]);
        if (!nearest_jws_[i_jw].CheckConstraints())
            goto skip;

        // skip over collisions
        for (unsigned j = i_jw + 1; j < nearest_jws_.size(); j++) {
            assert(i_door < door_info_.size());
            nearest_jws_[j].SetupForDoor(door_info_[i_door]);
            if (!nearest_jws_[j].CheckConstraints())
                continue;
            if (nearest_jws_[i_jw].CollisionCheck(nearest_jws_[j]))
                goto skip;
        }

        nearest_jws_[i_jw].door_ = i_door;
        nearest_jws_[i_jw].selected_ = true;
        active_jws_.push_back(i_jw);
        LogMsgDebug("pid={:03}, active jetway for door {}: {}", id_, i_door, nearest_jws_[i_jw].name());
        i_door++;
        if (i_door >= door_info_.size())
            break;

    skip:
        i_jw++;
    }

    if (active_jws_.empty())
        LogMsgDebug("pid={:03}, Oh no, no active jetways left in AutoSelectJws()!", id_);
}

// the state machine called from the flight loop
float OsPlane::JwStateMachine() {
    PushLogDebug pld(log_debug || id_ == 0);    // per default full logging only for my_plane

    if (state_ == kDisabled) {
        state_machine_next_ts_ = ::now + 2.0f;
        return 2.0f;
    }

    if (state_machine_next_ts_ > ::now)  // action is not due
        return state_machine_next_ts_ - ::now;

    State new_state{state_};

    // only MyPlane has a meaningful CheckTeleportation() implementation
    if (state_ > kIdle && CheckParkedTeleportation()) {
        LogMsgDebug("teleportation detected!");
        prev_state_ = state_;
        state_ = new_state = kIdle;
        state_change_ts_ = now;
        LogMsgDebug("new state: IDLE after teleportation");
        // FALLTHROUGH into IDLE below
    }

    unsigned n_done;

    switch (state_) {
        case kIdle:
            if (prev_state_ != kIdle) {
                // from anywhere to idle nullifies all selections and locks
                for (int ajw_idx : active_jws_)
                    nearest_jws_[ajw_idx].ResetJw();
                active_jws_.clear();

                nearest_jws_.clear();
            }

            if (on_ground_ && !beacon_on_) {
                // memorize position teleportation detection
                MemorizeParkedPos();

                // reset stale command invocations
                dock_requested();
                undock_requested();
                toggle_requested();

                new_state = kParked;
            }
            break;

        case kParked:
            if (!JwCtrl::FindNearestJetways({id_, x_, y_, z_, psi_, door_info_}, nearest_jws_)) {
                new_state = kCantDock;
                break;
            }

            // falling through adds much concurrency to the MP case as unused jetways get unlocked much earlier
            nearest_jws_seqno_++;  // for detecting changes in the nearest jetway list by the UI
            new_state = state_ = kSelectJws;
            LogMsgDebug("pid={:03}, new state: SELECT_JWS", id_);
            // FALLTHROUGH

        case kSelectJws:
            if (beacon_on_) {
                LogMsgDebug("pid={:03}, SELECT_JWS and beacon goes on", id_);
                new_state = kIdle;
                break;
            }

            if (auto_mode()) {
                AutoSelectJws();
                if (active_jws_.empty()) {  // e.g. collisions, locked jws
                    nearest_jws_.clear();
                    new_state = kCantDock;
                    break;
                }
            }

            // or wait for GUI selection
            if (active_jws_.size()) {
                for (int ajw_idx : active_jws_) {
                    JwCtrl& ajw = nearest_jws_[ajw_idx];
                    LogMsgDebug("pid={:03}, setting up active jw for door: {}", id_, ajw.door_);
                    ajw.SetupForDoor(door_info_[ajw.door_]);

                    if (ajw.door_ == 0)  // slightly slant towards the nose cone for door LF1
                        ajw.docked_rot2_ += 3.0f;
                }

                // unlock jws that were not selected as active jw
                for (auto& njw : nearest_jws_)
                    if (!njw.selected_)
                        njw.UnlockJw();

                new_state = kCanDock;
            }
            break;

        case kCanDock:
            if (beacon_on_) {
                LogMsgDebug("pid={:03}, CAN_DOCK and beacon goes on", id_);
                new_state = kIdle;
            }

            // mp planes always dock directly
            if (dock_requested() || toggle_requested()) {
                LogMsgDebug("pid={:03}, docking requested", id_);

                float start_ts = now + active_jws_.size() * 5.0f;
                for (int ajw_idx : active_jws_) {
                    // staggered start for docking high to low
                    start_ts -= 5.0f;
                    nearest_jws_[ajw_idx].SetupDockUndock(start_ts, with_alert_sound());
                }

                new_state = kDocking;
            }
            break;

        case kCantDock:
            if (!on_ground_ || beacon_on_) {
                new_state = kIdle;
                break;
            }
            break;

        case kDocking:
            n_done = 0;
            for (int ajw_idx : active_jws_) {
                if (nearest_jws_[ajw_idx].DockDrive())
                    n_done++;
            }

            if (n_done == active_jws_.size()) {
                if (call_pre_post_dock_cmd()) {
                    XPLMCommandRef cmdr = XPLMFindCommand("openSAM/post_dock");
                    if (cmdr)
                        XPLMCommandOnce(cmdr);
                }
                new_state = kDocked;
            } else {
                state_machine_next_ts_ = 0.0f;
                return kAnimInterval;
            }
            break;

        case kDocked:
            if (!on_ground_) {
                new_state = kIdle;
                break;
            }

            if (beacon_on_)
                LogMsgDebug("pid={:03}, DOCKED and beacon goes on", id_);

            if (beacon_on_ || undock_requested() || toggle_requested()) {
                LogMsgDebug("pid={:03}, undocking requested", id_);

                float start_ts = now + active_jws_.size() * 5.0f;
                for (int ajw_idx : active_jws_) {
                    // staggered start for undocking high to low
                    start_ts -= 5.0f;
                    nearest_jws_[ajw_idx].SetupDockUndock(start_ts, with_alert_sound());
                }

                if (call_pre_post_dock_cmd()) {
                    XPLMCommandRef cmdr = XPLMFindCommand("openSAM/pre_undock");
                    if (cmdr)
                        XPLMCommandOnce(cmdr);
                }

                new_state = kUndocking;
            }
            break;

        case kUndocking:
            n_done = 0;
            for (int ajw_idx : active_jws_) {
                if (nearest_jws_[ajw_idx].UndockDrive())
                    n_done++;
            }

            if (n_done == active_jws_.size())
                new_state = kIdle;
            else {
                state_machine_next_ts_ = 0.0f;
                return kAnimInterval;
            }
            break;

        default:
            LogMsgDebug("pid={:03}, Bad state {}", id_, (int)state_);
            new_state = kDisabled;
            break;
    }

    prev_state_ = state_;

    if (new_state != state_) {
        state_change_ts_ = now;
        LogMsgDebug("pid={:03}, jw state transition, {} -> {}, beacon: {}", id_, state_str_[state_], state_str_[new_state],
               beacon_on_);
        state_ = new_state;
        state_machine_next_ts_ = 0.0f;
        return -1;  // see you on next frame
    }

    state_machine_next_ts_ = ::now + 0.5f;
    return 0.5f;
}
