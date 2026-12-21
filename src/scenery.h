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

#include <numbers>
#include <string>
#include <vector>
#include <unordered_map>

#include "os_anim.h"

static constexpr float kD2R = std::numbers::pi/180.0;

class OsJetway;
struct OsJwModel;

namespace dgs {
    class AptAirport;
}

struct SceneryPacks {
    std::string openSAM_Library_path;
    std::string SAM_Library_path;

    std::vector<std::string> sc_paths;
    int opensam_lib_idx{-1}, sam_lib_idx{-1}, global_idx{-1};
    SceneryPacks(const std::string& xp_dir);
};

class Scenery {
   public:
    static std::vector<Scenery*> sceneries_;

    std::string name_;
    std::string arpt_icao_;
    std::string dir_pathname_;           // directory name of scenery
    std::string opensam_xml_pathname_;  // full path to the opensam.xml file, if any

    std::vector<SamObj> sam_objs_;
    std::vector<SamAnim> sam_anims_;

    std::unordered_map<std::string, OsJwModel*> jw_models_;  // local jw models for this scenery

    // 'iterators' into the global jw_list for the jetways learned from the scenery's opensam.xml.
    // Do not use for actual lookup, which is done by quadtree
    int jw_idx_start_ = 0;
    int jw_idx_end_ = 0;

    Scenery() {
        sam_objs_.reserve(50);
        sam_anims_.reserve(50);
    }

    // Not copyable or assignable
    Scenery(const Scenery&) = delete;
    Scenery(Scenery&&) noexcept = default;
    Scenery& operator=(const Scenery&) = delete;
    Scenery& operator=(Scenery&&) noexcept = delete;

    bool is_opensam() const { return !opensam_xml_pathname_.empty(); }

    // Update the <jetways> section of a scenery's sam.xml with the current jetway configuration, return whether successful
    bool UpdateOpenSamXml(const std::vector<OsJetway*> jw_instances);

    // a poor man's factory for creating sceneries, return max # of stands in sam sceneries
    static void CollectSceneries(const SceneryPacks& scp, bool manage_xp12_jetways, int& max_sam_stands);
};
