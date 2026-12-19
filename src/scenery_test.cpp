//
//    openSAM: open source SAM emulator for X Plane
//
//    Copyright (C) 2024, 2025  Holger Teutsch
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

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <cassert>
#include <print>

#include "scenery.h"
#include "jetway.h"
#include "os_jetway.h"
#include "xp12_jetway.h"
#include "os_anim.h"
#include "dgs/airport.h"

#include "log_msg.h"

#include "quadtree.h"
#include "quadtree.inl"

#include "flat_earth_math.h"
namespace fem = flat_earth_math;

const char *log_msg_prefix = "scenery_test: ";
bool log_debug{true};

std::string xp_dir{"E:/X-Plane-12-test/"};
std::vector<SamDrf> SamDrf::sam_drfs;
unsigned long long stat_sc_last;
std::vector<Jetway*> jw_list;

quadtree::LLQuadTree<double, Jetway, kMaxJwPerNode> jw_quadtree(40);
std::vector<OsJwModel*> os_jw_model_list;
void XP12Jetway::Animate() {};

void scenery_test() {
    std::cout << "scenery_test starting\n";

    try {
        SceneryPacks scp(xp_dir);
        int max_sam_stands;
        Scenery::CollectSceneries(scp, /* manage_xp12_jetways */ true, max_sam_stands);
        LogMsg("{} sceneries with sam jetways found, max stands: {}", Scenery::sceneries_.size(), max_sam_stands);
    } catch (const std::exception& ex) {
        LogMsg("fatal error: '{}', bye!", ex.what());
        return;   // bye
    }

    dgs::AptAirport::LoadingFinished();

    std::println("\n{} sceneries collected", Scenery::sceneries_.size());

    std::println("{} datarefs collected", SamDrf::sam_drfs.size());

    for (int i = 0; i < (int)SamDrf::sam_drfs.size(); i++) {
        SamDrf& drf = SamDrf::sam_drfs[i];
        std::println("{}: '{}', auto_play: {}, randomize_phase: {}, augment_wind_speed: {}",
                     i, drf.name, drf.autoplay, drf.randomize_phase, drf.augment_wind_speed);

        for (int j = 0; j < drf.n_tv; j++)
            std::println("   t: {:6.2f}, v: {:6.2f}", drf.t[j], drf.v[j]);

        std::println();
    }

    for (const auto sc : Scenery::sceneries_) {
        std::println("\nScenery '{}', is_opensam: {}, {} objects, {} animations, {} jetways",
                     sc->name_, sc->is_opensam(), sc->sam_objs_.size(), sc->sam_anims_.size(),
                     sc->jw_idx_end_ - sc->jw_idx_start_);
        std::println("  directory: '{}'", sc->dir_pathname_);

        std::println("\nObjects");
        for (auto& obj : sc->sam_objs_)
            std::println("'{}' {:5.6f} {:5.6f} {:5.6f} {:5.6f}", obj.id, obj.latitude,
                         obj.longitude, obj.elevation, obj.heading);

        std::println("\nAnimations");
        for (auto& anim : sc->sam_anims_)
            std::println("'{}' '{}', obj: '{}', drf: '{}'", anim.label, anim.title,
                         sc->sam_objs_[anim.obj_idx].id, SamDrf::sam_drfs[anim.drf_idx].name);

        std::println("\nJetway models");
        for (const auto& [id, ljw] : sc->jw_models_) {
            std::println("'{:<28}', height: {:.2f}, cabin_pos: {:.2f}, cabin_length: {:.2f}, wheel_diameter: {:.2f}, wheel_distance: {:.2f}, min_rot2: {:.2f}, max_rot2: {:.2f}, min_rot3: {:.2f}, max_rot3: {:.2f}, min_extent: {:.2f}, max_extent: {:.2f}, stair_pos: {:.2f}, stair_length: {:.2f}",
                         id, ljw->height, ljw->cabin_pos, ljw->cabin_length, ljw->wheel_diameter,
                         ljw->wheel_distance, ljw->min_rot2, ljw->max_rot2, ljw->min_rot3,
                         ljw->max_rot3, ljw->min_extent, ljw->max_extent, ljw->stair_pos,
                         ljw->stair_length);
            }
        std::println("\nJetways");
        for (auto i = sc->jw_idx_start_; i < sc->jw_idx_end_; i++) {
            const OsJetway* jw = static_cast<const OsJetway*>(jw_list[i]);
            assert(jw->class_code() == Jetway::kOsJw);
            std::println("{} id: '{}' ll:({:5.6f},{:5.6f}) door: {}", jw->name_, jw->model_id_,
                         jw->latitude_, jw->longitude_, jw->door_);
        }
        std::println("\n");
    }

    std::println("Library jetways");
    for (unsigned int i = 1; i < os_jw_model_list.size(); i++) {
        const OsJwModel *ljw = os_jw_model_list[i];
        std::println("'{}'; '{}', height: {:.2f}, cabin_pos: {:.2f}",
                     ljw->model_id, ljw->name, ljw->height, ljw->cabin_pos);
    }

    std::println("\napt.dat collected: {}\n", dgs::AptAirport::NumAirports());

    const auto eddf = dgs::AptAirport::LookupAirport("EDDF");
    if (eddf) {
        eddf->dump();
    }

    const auto ekbi = dgs::AptAirport::LookupAirport("EKBI");
    if (ekbi) {
        ekbi->dump();
    }

    double min_lat = 90.0, max_lat = -90.0, min_lon = 360.0, max_lon = -360.0;
    for (const auto& [s, a] : dgs::AptAirport::apt_airports_) {
        min_lat = std::min(min_lat, a->bbox_min_.lat);
        max_lat = std::max(max_lat, a->bbox_max_.lat);
        min_lon = std::min(min_lon, a->bbox_min_.lon);
        max_lon = std::max(max_lon, a->bbox_max_.lon);
    }

    std::println("\nGlobal Bounding box: {:.3f},{:.3f} -> {:.3f},{:.3f}",
                 min_lat, min_lon, max_lat, max_lon);

    // dgs::AptAirport::apt_quadtree_.Dump();

    const dgs::AptAirport* arpt = dgs::AptAirport::LocateAirport(fem::LLPos(50.032548, 8.514717));  // EDDF, slightly west inside bbox
    if (arpt)
        std::println("\nEDDF found by position lookup: {}", arpt->icao_);
    else
        std::println("\nEDDF not found by position lookup");

    // jw_quadtree.Dump();

    auto FilterNotUndefined = [](const Jetway* jw) { return !jw->is_undefined_; };

    auto search_around = [&](std::string_view location, float lat, float lon) {
        std::println("\n\nSearching in +-50m box around {}, ({}, {})\n", location, lat, lon);
        std::vector<Jetway*> found_items;
        quadtree::Box<double> search_box(lon, lat, 50);  // 50 m box around the stand
        std::unordered_map<Jetway*, bool> found_map = jw_quadtree.FindInBox(search_box, FilterNotUndefined);
        if (found_map.empty())
            std::println("\nNo jetways found by FindInBox");
        else {
            for (auto& [jw, _] : found_map)
                std::println("Found jetway by FindInBox: {}", jw->repr());
        }
    };

    search_around("EDDM stand 251A", 48.354206, 11.797650);
    search_around("EKCH stand A14", 55.627086, 12.641780);
    search_around("JFK stand A14", 40.6411414, -73.7927240);
}

int
main(int argc, char **argv) {
    scenery_test();
    return 0;
}
