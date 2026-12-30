//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2025, 2026  Holger Teutsch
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

#include <cstdlib>
#include <cmath>
#include <algorithm>

#include "XPLMGraphics.h"

#include "opensam.h"
#include "jwctrl.h"
#include "door_info.h"
#include "plane.h"
#include "jetway.h"
#include "xp12_jetway.h"
#include "quadtree.h"
#include "quadtree.inl"
#include "log_msg.h"

#include "flat_earth_math.h"
namespace fem = flat_earth_math;

namespace {

static constexpr float kDriveSpeed = 1.0f;       // m/s
static constexpr float kDriveAccel = 0.5f;       // m/s^2
static constexpr float kDriveEps = 0.05f;        // m, precision for driving distance
static constexpr float kTurnSpeed = 10.0f;       // °/s
static constexpr float kHeightSpeed = 0.1f;      // m/s
static constexpr float kBasicTimeout = 30.0f;    // s ( + extent based timeout)
static constexpr float kAlignDist = 1.0f;        // m abeam door
static constexpr float kCanopyCloseTime = 5.0f;  // s, time to close canopy after docking

struct Vec2 {
    float x, z;
};

static inline Vec2 operator-(const Vec2& a, const Vec2& b) {
    return {a.x - b.x, a.z - b.z};
}

static inline Vec2 operator+(const Vec2& a, const Vec2& b) {
    return {a.x + b.x, a.z + b.z};
}

static inline Vec2 operator*(float s, const Vec2& v) {
    return {v.x * s, v.z * s};
}

static inline Vec2 operator-(const Vec2& v) {
    return {-v.x, -v.z};
}

// 2 norm
static inline float len2(Vec2 v) {
    return std::sqrt(v.x * v.x + v.z * v.z);
}

// Helper for collision check, used for collision check between jetways
static inline float det(const Vec2& v1, const Vec2& v2) {
    return v1.x * v2.z - v1.z * v2.x;
}

bool CollisionCheck(const Vec2& S1, const Vec2& E1, const Vec2& S2, const Vec2& E2) {
    // S = start, E = end
    // we solve
    //  S1 + s * (E1 - S1) = S2 + t * (E2 - S2)
    //  s * (E1 - S1) + t * -(E2 - S2) = S2 - S1
    //          A                B          C
    // if the solutions for s, t are in [0,1] there is a collision

    Vec2 A = E1 - S1;
    Vec2 B = -(E2 - S2);
    Vec2 C = S2 - S1;

    float d = det(A, B);
    if (std::abs(d) < 0.2f)
        return false;
    float s = det(C, B) / d;
    float t = det(A, C) / d;
    // LogMsgDebug("collision check between start1: ({:.2}, {:.2}), end1: ({:.2}, {:.2}) and start2: ({:.2}, {:.2}), end2: ({:.2}, {:.2}), s = {:.2}, t = {:.2}",
    //     S1.x, S1.z, E1.x, E1.z, S2.x, S2.z, E2.x, E2.z, s, t);

    // we allow a bit of leeway for the start and end points
    if (is_between(t, -0.1f, 1.1f) && is_between(s, -0.1f, 1.1f)) {
        LogMsgDebug("collision detected");
        return true;
    }

    return false;
}

// A simple (and cheap) speed controller that uses a constant acceleration model
//
// v(t) = a * t
// s(t) = a/2 * t^2
// v(s) = sqrt(2 * a * s)
// s(v) = v^2 / (2 * a)
//
class SpeedCtrl {
    static constexpr float kMinSpeedRat = 0.1f;
    const float v_min_, v_max_, a_;
    float v_;

   public:
    SpeedCtrl(float max_speed, float acceleration)
        : v_min_(kMinSpeedRat * max_speed), v_max_(max_speed), a_(acceleration), v_(0.0f) {
        }

    float Speed(float dt, float dist_to_target) {
        assert(dist_to_target >= 0.0f);
        float stopping_dist = v_ * v_ / (2.0f * a_);

        // avoid oscillations, favor decelaration
        if (dist_to_target > stopping_dist + 0.2f)
            v_ += a_ * dt;
        else if (dist_to_target < stopping_dist + 0.1f)
            v_  -= a_ * dt;

        // don't go below v_min_ in order to avoid starvation
        v_ = std::clamp(v_, v_min_, v_max_);
        // LogMsg("dist_to_target = {:.3f}, speed = {:.3f}", dist_to_target, v_);
        return v_;
    }
};

} // namespace

// fill in all values that are independent of the door
JwCtrl::JwCtrl(Jetway* jw, const JwCtrlPlaneInfo& plane_info) : jw_(jw) {
    plane_id_ = plane_info.id;

    // rotate into plane local frame
    double dx = jw_->x_ - plane_info.x;
    double dz = jw_->z_ - plane_info.z;
    float plane_psi = plane_info.psi;

    double sin_psi = fem::sin_d(plane_psi);
    double cos_psi = fem::cos_d(plane_psi);

    x_ =  cos_psi * dx + sin_psi * dz;
    z_ = -sin_psi * dx + cos_psi * dz;
    y_ = (jw_->y_ + jw_->height_) - plane_info.y;
    psi_ = fem::RA(jw_->psi_ - plane_psi);

    // parked position
    float rot1_d = fem::RA((jw_->initial_rot1_ + psi_) - 90.0f);  // plane frame
    float r = jw_->initial_extent_ + jw_->cabin_pos_;
    parked_x_ = x_ + r * fem::cos_d(rot1_d);
    parked_z_ = z_ + r * fem::sin_d(rot1_d);
}

JwCtrl::~JwCtrl() {
    anim_cr_ = nullptr;
    jw_->warnlight_ = 0;
    jw_->AlertOff();

    if (jw_->is_locked())
        jw_->Unlock();
}

// convert tunnel end at (cabin_x, cabin_z) to dataref values; rot2, rot3 can be nullptr
// Simplified math for small rot3 <= 5°!
void JwCtrl::XzToSamDref(float cabin_x, float cabin_z, float& rot1, float& extent, float* rot2, float* rot3) {
    float dist = std::hypot(cabin_x - x_, cabin_z - z_);

    float rot1_d = fem::R2D(std::atan2(cabin_z - z_, cabin_x - x_));  // door frame
    rot1 = fem::RA(rot1_d + 90.0f - psi_);
    extent = dist - jw_->cabin_pos_;

    // angle 0° plane frame  -> hdgt -> jw_ frame -> diff to rot1
    float r2 = fem::RA(0.0f + 90.0f - psi_ - rot1);
    if (rot2)
        *rot2 = r2;

    if (rot3) {
        float net_length = dist + jw_->cabin_length_ * fem::cos_d(r2);
        float sin_rot3 = -(y_ - docked_y_) / net_length;
        if (std::abs(sin_rot3) > 1.0f) {
            LogMsgDebug("data corrupted");
            *rot3 = 0.0f;
            error_disabled = true;
            return;
        }

        *rot3 = fem::R2D(std::asin(sin_rot3));
    }
}

//
// fill in geometry data related to specific door
//
void JwCtrl::SetupForDoor(const DoorInfo& door_info) {
    // door position in plane local frame
    docked_x_ = door_info.x - jw_->cabin_length_;
    docked_z_ = door_info.z;
    docked_y_ = door_info.y;
    // align point for the jetway approach
    ap_x_ = docked_x_ - kAlignDist;
    ap_z_ = docked_z_;

    XzToSamDref(docked_x_, docked_z_, docked_rot1_, docked_extent_, &docked_rot2_, &docked_rot3_);
}

bool JwCtrl::CheckConstraints() const noexcept {
    return (is_between(docked_rot1_, jw_->min_rot1_, jw_->max_rot1_) &&
            is_between(docked_rot2_, jw_->min_rot2_, jw_->max_rot2_) &&
            is_between(docked_extent_, jw_->min_extent_, jw_->max_extent_));
}

// a fuzzy comparator for jetway by door number
// that will only give an approximate ordering that we will refine with a collision checks
bool operator<(const JwCtrl& a, const JwCtrl& b) noexcept{
    // height goes first
    if (a.jw_->height_ < b.jw_->height_ - 1.0f)
        return true;

    if (a.jw_->height_ > b.jw_->height_ + 1.0f)
        return false;

    // then z
    if (a.z_ < b.z_ - 0.5f)
        return true;

    if (a.z_ > b.z_ + 0.5f)
        return false;

    // then x, further left (= towards -x) is higher
    if (a.x_ < b.x_)
        return false;

    if (a.x_ > b.x_)
        return true;

    return true;
}

// filter list of jetways near_jws_map[] for candidates and add them to nearest_jws[]
static void FilterCandidates(const JwCtrlPlaneInfo& plane_info, int i_door,
                             std::unordered_map<Jetway*, bool> near_jws_map, std::vector<JwCtrl>& nearest_jws) {
    LogMsgDebug("pid={:03}, Filter for door {}", plane_info.id, i_door);

    const DoorInfo& door_info = plane_info.door_info[i_door];

    // Find the nearest jetways on the left and do some heuristics
    int invisible_jws = 0;
    for (auto& [jw, _] : near_jws_map) {
        if (jw->obj_ref_gen_ < ref_gen) {  // not visible -> not dockable
            invisible_jws++;
            continue;
        }

        if (jw->is_locked())
            continue;

        // check whether already in list
        bool have_duplicate = false;
        for (const auto& jwc : nearest_jws)
            if (jwc.jw_ == jw) {
                LogMsgDebug("pid={:03}, skipping duplicate candidate {}", plane_info.id, jw->name_);
                have_duplicate = true;
                break;
            }

        if (have_duplicate)
            continue;

        // LogMsgDebug("pid={:03d}, {} door {}, global: x: {:5.3f}, z: {:5.3f}, y: {:5.3f}, psi: {:4.1f}", plane.id_,
        //     jw->name_, jw->door_, jw->x_, jw->z_, jw->y_, jw->psi_);

        // set up a tentative JwCtrl ...
        JwCtrl njw(jw, plane_info);
        njw.SetupForDoor(door_info);

        // ... and send it through the filters ...
        if (njw.x_ > 1.0f ||
            is_between(fem::RA(njw.psi_ + jw->initial_rot1_), -130.0f, 20.0f) ||  // on the right side or pointing away
            njw.x_ < -80.0f || std::abs(njw.z_) > 80.0f) {                       // or far away
            if (std::abs(njw.x_) < 120.0f && std::abs(njw.z_) < 120.0f)  // don't pollute the log with jws VERY far away
                LogMsgDebug(
                    "pid={:03}, too far or pointing away: {}, x: {:.2}, z: {:.2}, (njw.psi + jw->initial_rot1_): {:0.1f}",
                    plane_info.id, jw->name_, njw.x_, njw.z_, njw.psi_ + jw->initial_rot1_);
            continue;
        }

        if (!njw.CheckConstraints()) {
            LogMsgDebug("jw: {} for door {}, rot1: {:0.1f}, rot2: {:0.1f}, rot3: {:0.1f}, extent: {:0.1f}", jw->name_,
                   jw->door_, njw.docked_rot1_, njw.docked_rot2_, njw.docked_rot3_, njw.docked_extent_);
            LogMsgDebug("  does not fulfil min max criteria in opensam.xml");
            continue;
        }

        // ... survived, add to list
        LogMsgDebug(
            "--> pid={:03}, candidate {}, door {}, door frame: x: {:5.3f}, z: {:5.3f}, y: {:5.3f}, psi: {:4.1f}, "
            "rot1: {:0.1f}, extent: {:.1f}",
            plane_info.id, jw->name_, jw->door_, njw.x_, njw.z_, njw.y_, njw.psi_,
            njw.docked_rot1_, njw.docked_extent_);

        nearest_jws.push_back(std::move(njw));
    }

    if (invisible_jws > 0)
        LogMsgDebug("skipped {} invisible of {} total jetways", invisible_jws, near_jws_map.size());
}

// find nearest jetways, order by door number, hopefully
// static member, called by Plane
int JwCtrl::FindNearestJetways(const JwCtrlPlaneInfo& plane_info, std::vector<JwCtrl>& nearest_jws) {
    int n_doors = plane_info.door_info.size();
    if (n_doors == 0) {
        LogMsgDebug("acf has no doors!");
        return 0;
    }

    // in case we move from a SAM airport to one with XP12 default
    // or autogate jetways this test never executes in the data accessors
    // so we may end up with a stale cache
    CheckRefFrameShift();

    double plane_lat, plane_lon, plane_alt;
    XPLMLocalToWorld(plane_info.x, plane_info.y, plane_info.z, &plane_lat, &plane_lon, &plane_alt);

    static constexpr float kMaxDist = 60.0f;  // m, max distance to consider a jetway as a candidate

    quadtree::Box<double> search_box(plane_lon, plane_lat, kMaxDist);  // +-60 m search box
    std::unordered_map<Jetway*, bool> near_jws_map =
        jw_quadtree.FindInBox(search_box, [](const Jetway* jw) { return !jw->is_undefined_; });
    if (near_jws_map.empty()) {
        LogMsgDebug("no jetways found around plane position, in a box of {:0.1f} m around ll: ({:.6}, {:.6})", kMaxDist,
               plane_lat, plane_lon);
        return 0;
    }

    LogMsgDebug("found {} jetways around plane position", near_jws_map.size());

    nearest_jws.clear();
    for (int i = 0; i < n_doors; i++)
        FilterCandidates(plane_info, i, near_jws_map, nearest_jws);

    // sort for door assignment
    std::sort(nearest_jws.begin(), nearest_jws.end());

    if (nearest_jws.size() >= 2 && plane_info.door_info.size() >= 2) {
        nearest_jws[0].SetupForDoor(plane_info.door_info[0]);
        nearest_jws[1].SetupForDoor(plane_info.door_info[1]);
        Vec2 start0{nearest_jws[0].x_, nearest_jws[0].z_};
        Vec2 end0{nearest_jws[0].docked_x_, nearest_jws[0].docked_z_};

        Vec2 start1{nearest_jws[1].x_, nearest_jws[1].z_};
        Vec2 end1{nearest_jws[1].docked_x_, nearest_jws[1].docked_z_};
        LogMsgDebug("nearest jw 0 {}: start: ({:.2}, {:.2}), end: ({:.2}, {:.2})", nearest_jws[0].jw_->name_, start0.x, start0.z, end0.x, end0.z);
        LogMsgDebug("nearest jw 1 {}: start: ({:.2}, {:.2}), end: ({:.2}, {:.2})", nearest_jws[1].jw_->name_, start1.x, start1.z, end1.x, end1.z);
        bool collision = ::CollisionCheck(start0, end0, start1, end1);
        LogMsgDebug("collision check between nearest 2 jetways: {}", collision ? "collision" : "no collision");

        // We run a collision check between the first 2
         if (collision) {
            LogMsgDebug("collision detected between the 2 nearest jetways, swapping them and hoping for the best");
            std::swap(nearest_jws[0], nearest_jws[1]);
        }
    }

    // fabricate names for jetways that don't have one
    int i = 1;
    for (auto& njw : nearest_jws) {
        Jetway* jw = njw.jw_;
        if (jw->name_.empty()) {
            if (jw->base_name_.length() > 10)
                jw->name_ = jw->base_name_.substr(0, 10);
            else
                jw->name_ = jw->base_name_;
            jw->name_ = jw->name_ + "_" + std::to_string(i);
        }
        i++;
    }

    // trim to a reasonable number of candidates, we don't want to lock too many jetways
    unsigned int max_njws = plane_info.door_info.size() + 2;  // we allow for 2 extra jetways for the case that the nearest ones are not a good match
    if (nearest_jws.size() > max_njws)
        nearest_jws.erase(nearest_jws.begin() + max_njws, nearest_jws.end());   // we don't have a default constructor -> can't just resize

    for (const auto& njw : nearest_jws)
        njw.jw_->Lock(plane_info.id);

    return nearest_jws.size();
}

// check whether extended nearest njw would crash into parked njw2
bool JwCtrl::CollisionCheck(const JwCtrl& njw2) {
    static constexpr float kJwWidth = 3.0f;  // m, we assume a width of the jetway for the collision check
    LogMsgDebug("collision check between extended nearest jw {} and parked jw {}", jw_->name_, njw2.jw_->name_);

    // keep in mind the strange coordinate system with x right and z back
    // in order to get a "tradional" orientation we flip z. From a a top-down view we have x right, z up.
    Vec2 s1{x_, -z_};
    Vec2 e1{docked_x_, -docked_z_};

    Vec2 s2{njw2.x_, -njw2.z_};
    Vec2 e2{njw2.parked_x_, -njw2.parked_z_};
    LogMsgDebug("checking line segments: start1: ({:.2}, {:.2}), end1: ({:.2}, {:.2}) and start2: ({:.2}, {:.2}), end2: ({:.2}, {:.2})",
           s1.x, s1.z, e1.x, e1.z, s2.x, s2.z, e2.x, e2.z);

    Vec2 dir = e1 - s1;
    Vec2 ortho_dir{-dir.z, dir.x};  // orthogonal vector for width
    float len = len2(dir);
    if (len < 0.01f)
        return false;  // degenerate case, start and end are the same

    ortho_dir = (0.5f * kJwWidth / len) * ortho_dir;
    Vec2 s1_left = s1 + ortho_dir;
    Vec2 e1_left = e1 + ortho_dir;
    Vec2 s1_right = s1 - ortho_dir;
    Vec2 e1_right = e1 - ortho_dir;

    dir = e2 - s2;
    len = len2(dir);
    if (len < 0.01f)
        return false;  // degenerate case, start and end are the same

    ortho_dir = (0.5f * kJwWidth / len) * Vec2{-dir.z, dir.x};
    Vec2 s2_left = s2 + ortho_dir;
    Vec2 e2_left = e2 + ortho_dir;
    Vec2 s2_right = s2 - ortho_dir;
    Vec2 e2_right = e2 - ortho_dir;

    // LogMsgDebug("expanded line segments for collision check: start1_left: ({:.2}, {:.2}), end1_left: ({:.2}, {:.2}) and start1_right: ({:.2}, {:.2}), end1_right: ({:.2}, {:.2})",
    //     s1_left.x, s1_left.z, e1_left.x, e1_left.z, s1_right.x, s1_right.z, e1_right.x, e1_right.z);
    // LogMsgDebug("expanded line segments for collision check: start2_left: ({:.2}, {:.2}), end2_left: ({:.2}, {:.2}) and start2_right: ({:.2}, {:.2}), end2_right: ({:.2}, {:.2})",
    //     s2_left.x, s2_left.z, e2_left.x, e2_left.z, s2_right.x, s2_right.z, e2_right.x, e2_right.z);

    // check s1_left against all 4 walls of the parked jetway
    if (::CollisionCheck(s1_left, e1_left, s2_right, e2_right) ||   // along axis
        ::CollisionCheck(s1_left, e1_left, s2_right, s2_left) ||    // wall at rotunda
        ::CollisionCheck(s1_left, e1_left, e2_right, e2_left))      // wall at cabin
        return true;

    // check s1_right against all 4 walls of the parked jetway
    if (::CollisionCheck(s1_right, e1_right, s2_right, e2_right) ||   // along axis
        ::CollisionCheck(s1_right, e1_right, s2_right, s2_left) ||    // wall at rotunda
        ::CollisionCheck(s1_right, e1_right, e2_right, e2_left))      // wall at cabin
        return true;

    return false;
}

// all the animation methods
bool JwCtrl::RotateWheelBase(float wb_rot, float dt) {
    float delta_rot = fem::RA(wb_rot - jw_->wheelrotatec_);

    // optimize rotation
    if (delta_rot > 90.0f)
        delta_rot -= 180.0f;
    else if (delta_rot < -90.0f)
        delta_rot += 180.0f;

    // LogMsgDebug("wb_rot: {:.2}, delta_rot: {:.2}, wheelrotatec: {:.2}", wb_rot, delta_rot, jw_->wheelrotatec_);

    // wheel base rotation
    bool done = true;
    float d_rot;
    if (std::abs(delta_rot) > 2.0f) {
        d_rot = dt * kTurnSpeed;
        // LogMsgDebug("turning wheel base by {:.2}°", d_rot);
        if (delta_rot < 0.0f)
            d_rot = -d_rot;

        jw_->wheelrotatec_ += d_rot;

        done = false;  // must wait
    } else {
        d_rot = delta_rot;
        jw_->wheelrotatec_ += delta_rot;
    }

    float da_rot = d_rot * (jw_->wheel_distance_ / jw_->wheel_diameter_);

    jw_->wheelrotatel_ += da_rot;
    jw_->wheelrotater_ -= da_rot;
    return done;
}

// rotation1 + extend
void JwCtrl::Rotate1Extend(double cabin_x, double cabin_z) {
    XzToSamDref(cabin_x, cabin_z, jw_->rotate1_, jw_->extent_, nullptr, nullptr);
    jw_->SetWheelsStairs();
}

// rotation 3
bool JwCtrl::Rotate3(float rot3, float dt) {
    // rot3 is only a few degrees so we must use a small tolerance
    if (std::abs(jw_->rotate3_ - rot3) < 0.03f)
        return true;

    float d_rot3 = fem::R2D(dt * kHeightSpeed / (jw_->cabin_pos_ + jw_->extent_));  // strictly it's atan
    if (jw_->rotate3_ >= rot3)
        jw_->rotate3_ = std::max(jw_->rotate3_ - d_rot3, rot3);
    else
        jw_->rotate3_ = std::min(jw_->rotate3_ + d_rot3, rot3);

    jw_->SetWheelsStairs();
    return false;
}

// rotation 2
bool JwCtrl::Rotate2(float rot2, float dt) {
    if (std::abs(jw_->rotate2_ - rot2) < 0.5f)
        return true;

    float d_rot2 = dt * kTurnSpeed;
    if (jw_->rotate2_ >= rot2)
        jw_->rotate2_ = std::max(jw_->rotate2_ - d_rot2, rot2);
    else
        jw_->rotate2_ = std::min(jw_->rotate2_ + d_rot2, rot2);
    return false;
}

// animate wheels for straight driving
void JwCtrl::AnimateWheels(float wb_rot, float ds) {
    if (std::abs(fem::RA(wb_rot - jw_->wheelrotatec_)) > 90.0f)
        ds = -ds;
    // LogMsgDebug("wb_rot_: {:.2}, wheelrotatec: {:.2}, ds: {:0.3f}", wb_rot, jw_->wheelrotatec_, ds);

    float ds_deg = fem::R2D(ds / jw_->wheel_diameter_); // delta in degrees
    jw_->wheelrotatel_ += ds_deg;
    jw_->wheelrotater_ += ds_deg;
}

// drive jetway
bool JwCtrl::DriveJw() {
    if (!anim_cr_)
        return true;    // nothing to do

    const auto status = anim_cr_->Step();
    bool res = (status != Stepper::kContinue);
    if (res)
        anim_cr_ = nullptr;  //-> done
    return res;
}

void JwCtrl::SetupDockUndock(float start_ts, bool with_sound, bool undocking) {
    if (undocking)
        anim_cr_ = std::make_unique<Stepper>(UndockAnimation(start_ts, with_sound));
    else
        anim_cr_ = std::make_unique<Stepper>(DockAnimation(start_ts, with_sound));
}

// run the animation
Stepper JwCtrl::DockAnimation(float start_ts, bool with_sound) {
    if (state_ != kParked) {  // something went wrong
        LogMsgDebug("pid={:03} DockAnimation() called in wrong state!", plane_id_);
        co_return;
    }

    float dt, rot1_d, last_step_ts;
    float timeout_ts = start_ts + kBasicTimeout + (docked_extent_ + jw_->extent_) / kDriveSpeed;

    auto NextStep = [&]() {
        jw_->Animate();
        dt = now - last_step_ts;
        last_step_ts = now;
        rot1_d = fem::RA((jw_->rotate1_ + psi_) - 90.0f);  // plane frame
    };

    auto CheckTmo = [&]() {
        if (now > timeout_ts) {
            // snap to docked position
            LogMsgDebug("pid={:03} DockAnimation() timeout!", plane_id_);
            jw_->warnlight_ = 0;
            jw_->AlertOff();
            state_ = kDocked;
            jw_->rotate1_ = docked_rot1_;
            jw_->rotate2_ = docked_rot2_;
            jw_->rotate3_ = docked_rot3_;
            jw_->extent_ = docked_extent_;
            cabin_x_ = docked_x_;
            cabin_z_ = docked_z_;
            return Stepper::kAborted;
        }
        return Stepper::kContinue;
    };

    while (now < start_ts)
        co_yield Stepper::kContinue;

    if (with_sound)
        jw_->AlertOn();
    jw_->warnlight_ = 1;

    last_step_ts = now;
    co_yield Stepper::kContinue;    // yield to get an initial dt

    SpeedCtrl drive_sc(kDriveSpeed, kDriveAccel);

    // drive to AP
    cabin_x_ = parked_x_;
    cabin_z_ = parked_z_;

    while (true) {
        NextStep();
        float dx = ap_x_ - cabin_x_;
        float dz = ap_z_ - cabin_z_;
        float dist = std::hypot(dx, dz);

        float speed = drive_sc.Speed(dt, dist);
        float ds = dt * speed;

        float eps = std::max(2.0f * ds, kDriveEps);
        if (dist < eps) {
            // LogMsgDebug("align point reached reached");
            break;
        }

        // Well, the wheels are somewhat behind of the cabin so this is only approximate
        // but doesn't make much of a difference.
        float drive_angle = fem::R2D(std::atan2(dz, dx));

        // wb_rot is drive_angle in the 'tunnel frame'
        float wb_rot = fem::RA(drive_angle - rot1_d);

        // avoid compression of jetway
        if (jw_->extent_ <= jw_->min_extent_ && wb_rot < -90.0f) {
            wb_rot = -90.0f;
            drive_angle = fem::RA(rot1_d + -90.0f);
        }

        cabin_x_ += dx / dist * ds;
        cabin_z_ += dz / dist * ds;

        while (!RotateWheelBase(wb_rot, dt)) {
            co_yield CheckTmo();
            NextStep();
        }

        // rotation2, look to door while a bit farther away from AP
        float tgt_rot2;
        if (cabin_x_ < (ap_x_ - 1.0f) || cabin_z_ < (ap_z_ - 2.0f)) {
            float angle_to_door = fem::R2D(std::atan2(docked_z_ - cabin_z_, docked_x_ - cabin_x_));
            tgt_rot2 = fem::RA(angle_to_door + 90.0f - psi_ - jw_->rotate1_);   // -> door frame
        } else
            tgt_rot2 = docked_rot2_;    // when closing up turn to final rotation

        Rotate2(tgt_rot2, dt);
        Rotate1Extend(cabin_x_, cabin_z_);
        Rotate3(docked_rot3_, dt);
        AnimateWheels(wb_rot, ds);
        co_yield CheckTmo();
    }

    // at AP
    // align cabin rotation + height
    float wb_rot = fem::RA(-rot1_d);     // straight to the door
    while (true) {
        NextStep();

        // use the time to rotate the wheel base towards the door
        RotateWheelBase(wb_rot, dt);

        // rotation 2 + 3 must be at target now
        if (Rotate2(docked_rot2_, dt) && Rotate3(docked_rot3_, dt)) {
            break;
        }

        co_yield CheckTmo();
    }

    // drive to door along +x
    while (true) {
        NextStep();
        float wb_rot = fem::RA(-rot1_d);
        while (!RotateWheelBase(wb_rot, dt)) {
            co_yield CheckTmo();
            NextStep();
        }

        cabin_x_ = std::min(cabin_x_, docked_x_);  // don't drive beyond the target point

        // ramp down speed when approaching the plane
        float speed = drive_sc.Speed(dt, docked_x_ - cabin_x_);
        float ds = dt * speed;

        cabin_x_ += ds;

        Rotate1Extend(cabin_x_, cabin_z_);
        AnimateWheels(wb_rot, ds);

        float eps = std::max(2.0f * dt * kDriveSpeed, kDriveEps);
        if (std::abs(docked_x_ - cabin_x_) < eps) {
            LogMsgDebug("door reached");
            jw_->warnlight_ = 0;
            jw_->AlertOff();
            break;
        }

        co_yield CheckTmo();
    }

    // at door, close canopy
    while (jw_->canopy_ < 0.98f) {
        NextStep();
        jw_->canopy_ += dt / kCanopyCloseTime;
        // LogMsgDebug("closing canopy: {:.2}", jw_->canopy_);
        if (jw_->canopy_ > 1.0f)
            jw_->canopy_ = 1.0f;
        co_yield CheckTmo();
    }

    jw_->canopy_ = 1.0f;  // fully open
    state_ = kDocked;
    LogMsgDebug("docked");
    co_return;
}

Stepper JwCtrl::UndockAnimation(float start_ts, bool with_sound) {
    if (state_ != kDocked) {  // something went wrong
        LogMsgDebug("pid={:03} UndockAnimation() called in wrong state!", plane_id_);
        co_return;
    }

    float dt, rot1_d, last_step_ts;
    float timeout_ts = start_ts + kBasicTimeout + (docked_extent_ + jw_->extent_) / kDriveSpeed;

    auto NextStep = [&]() {
        jw_->Animate();
        dt = now - last_step_ts;
        last_step_ts = now;
        rot1_d = fem::RA((jw_->rotate1_ + psi_) - 90.0f);  // plane frame

        // continue closing canopy
        if (jw_->canopy_ == 0.0f)
            return;
        jw_->canopy_ -= dt / kCanopyCloseTime;
        if (jw_->canopy_ < 0.0f)
            jw_->canopy_ = 0.0f;
    };

    auto CheckTmo = [&]() {
        if (now > timeout_ts) {
            LogMsgDebug("pid={:03} UndockDrive() timeout!", plane_id_);
            state_ = kParked;
            jw_->Reset();
            return Stepper::kAborted;
        }
        return Stepper::kContinue;
    };

    while (now < start_ts)
        co_yield Stepper::kContinue;

    if (with_sound)
        jw_->AlertOn();
    jw_->warnlight_ = 1;

    last_step_ts = now;
    co_yield Stepper::kContinue;  // yield to get an initial dt

    // open canopy
    while (jw_->canopy_ > 0.7f) {  // just an initial retract, then start driving
        NextStep();                // continues to move the canopy
        co_yield CheckTmo();
    }

    SpeedCtrl drive_sc(kDriveSpeed, kDriveAccel);

    // drive to AP = straight along -x
    while (true) {
        NextStep();
        float eps = std::max(2.0f * dt * kDriveSpeed, kDriveEps);
        float dist = std::abs(ap_x_ - cabin_x_);
        if (dist < eps) {
            LogMsgDebug("align point reached reached");
            break;
        }

        float speed = drive_sc.Speed(dt, dist);   // we don't stop at the AP
        float ds = dt * speed;
        cabin_x_ -= ds;

        float wb_rot = fem::RA(180.0f - rot1_d);
        while (!RotateWheelBase(wb_rot, dt)) {
            co_yield CheckTmo();
            NextStep();
        }

        Rotate1Extend(cabin_x_, cabin_z_);
        AnimateWheels(wb_rot, ds);
        co_yield CheckTmo();
    }

    // drive to parked position
    while (true) {
        NextStep();
        float dx = parked_x_ - cabin_x_;
        float dz = parked_z_ - cabin_z_;
        float dist = std::hypot(dx, dz);

        float speed = drive_sc.Speed(dt, dist);
        float ds = dt * speed;

        float eps = std::max(2.0f * ds, kDriveEps);
        if (dist < eps)
            break;

        float drive_angle = fem::R2D(std::atan2(dz, dx));

        // wb_rot is drive_angle in the 'tunnel frame'
        float wb_rot = fem::RA(drive_angle - rot1_d);

        // avoid compression of jetway
        if (jw_->extent_ <= jw_->min_extent_ && wb_rot > 90.0f) {
            wb_rot = 90.0f;
            drive_angle = fem::RA(rot1_d + 90.0f);
        }

        cabin_x_ += dx / dist * ds;
        cabin_z_ += dz / dist * ds;

        while (!RotateWheelBase(wb_rot, dt)) {
            co_yield CheckTmo();
            NextStep();
        }

        Rotate2(jw_->initial_rot2_, dt);
        Rotate3(jw_->initial_rot3_, dt);
        Rotate1Extend(cabin_x_, cabin_z_);
        AnimateWheels(wb_rot, ds);
        co_yield CheckTmo();
    }

    state_ = kParked;
    jw_->warnlight_ = 0;
    jw_->AlertOff();
    // after a valid undock save the current position as the parked position,
    // so we avoid the micro jumps from a Reset() call
    LogMsgDebug("park position reached, saving current position as parked position");
    jw_->initial_extent_ = jw_->extent_;
    jw_->initial_rot1_ = jw_->rotate1_;
    jw_->initial_rot2_ = jw_->rotate2_;
    jw_->initial_rot3_ = jw_->rotate3_;
    jw_->Unlock();
    co_return;  // done
}

void JwCtrl::UnlockJw() noexcept{
    jw_->Unlock();
}

const std::string& JwCtrl::name() const noexcept{
    return jw_->name_;
}

void JwCtrl::ResetJw() {
    jw_->Reset();
    jw_->Animate();
}

// static
void JwCtrl::Init() {
}
