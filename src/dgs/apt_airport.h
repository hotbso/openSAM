//
//    AutoDGS / openSAM: ManageVDGS
//
//    Copyright (C) 2026 Holger Teutsch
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
#include <string_view>
#include <vector>
#include <unordered_map>

#include "flat_earth_math.h"
#include "quadtree.h"

extern void scenery_test();  // for testing purposes, to access private members
class Scenery;

namespace dgs {

// The airport database as loaded at plugin start and then stays unmodified.
// Pointers to AptStand and AptAirport therefore never become dangling.
// Hence we use raw pointers here.
struct AptStand {
	std::string name;
	double lon, lat;
	float hdgt;
    bool has_xp12_jw{false};
    char size_code_letter{' '};
};

// code 100 data
struct AptRunway {
    std::string name;
    flat_earth_math::LLPos end1, end2;
    flat_earth_math::Vec2 cl;   // center line unit vector, end1 -> end2
    double len;
    float width;
};

// code 1500 data
struct AptJetway {
    flat_earth_math::LLPos pos;
    float hdgt;
    int style, length_code;
    float length;
    float cabin_hdgt;
    bool override_1501{false};  // object override with 1501 record detected

    // derived values
    std::string_view arpt_icao;
    std::string_view stand_name;
    flat_earth_math::LLPos cabin;  // = pos + length * dir(hdgt)
};

class AptAirport {
   protected:
    friend void ::scenery_test();  // for testing purposes, to access private members

    static constexpr unsigned int kMaxAirportsPerNode = 10;
    static std::unordered_map<std::string, AptAirport*> apt_airports_;
    static quadtree::LLQuadTree<double, AptAirport, kMaxAirportsPerNode> apt_quadtree_;  // for fast lookup by position

    bool has_twr_{false};       // has tower frequency
    bool placeholder_{false};   // temporary placeholder, e.g. no_autodgs marker present

    flat_earth_math::LLPos bbox_min_, bbox_max_;  // bounding box of this airport
    std::vector<AptRunway> rwys_;

    void ComputeBBox() noexcept;

   public:
    const std::string icao_;
    bool has_xp12_jws_{false};   // has XP12 jetways
    Scenery* scenery_{nullptr};  // non-owning pointer to the scenery that owns this airport, if any
    std::vector<AptStand> stands_;

    AptAirport(const std::string& name) : icao_(name) {}
    AptAirport(const AptAirport&) = delete;
    AptAirport(const AptAirport&&) = delete;
    AptAirport& operator=(const AptAirport&) = delete;
    AptAirport& operator=(const AptAirport&&) = delete;

    // Parse apt.dat, enter data into apt_airports_.
    // An apt.dat may contain multiple airports.
    // If placeholder is true, a dummy record with that id will be kept as a placeholder.
    // This will shadow later airports with the same id. Placeholder airports will be discarded in
    // LoadingFinished().
    // Append jetway records to the provided vector.
    // The Scenery pointer 'sc' is associated with all airports parsed from this apt.dat.
    // -> true if *any* airport was successfully parsed, false otherwise
    static bool ParseAptDat(const std::string& fn, bool placeholder, bool filter_autodgs,
                            std::vector<AptJetway>& jetways, int& total_stands, Scenery* sc);

    static int NumAirports() { return apt_airports_.size(); }
    static void LoadingFinished();  // call after all airports have been loaded to build the quadtree

    // lookup by name
    static const AptAirport* LookupAirport(const std::string& airport_id);
    // lookup by position
    static const AptAirport* LocateAirport(const flat_earth_math::LLPos& pos);

    void dump() const;

    // for the quadtree
    double lon() const { return (bbox_min_.lon + bbox_max_.lon) / 2; }  // center point
    double lat() const { return (bbox_min_.lat + bbox_max_.lat) / 2; }
    quadtree::Box<double> bounds() const { return {bbox_min_.lon, bbox_min_.lat, bbox_max_.lon, bbox_max_.lat}; }
    bool deleted() const { return false; }
    std::string repr() const { return icao_; }
};

} // namespace dgs
