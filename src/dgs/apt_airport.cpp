//
//    AutoDGS: Show Marshaller or VDGS at default airports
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

#include <cstring>
#include <fstream>
#include <unordered_map>
#include <algorithm>
#include <numbers>

#include "dgs_impl.h"
#include "apt_airport.h"
#include "quadtree.inl"
#include "log_msg.h"

namespace dgs {

static constexpr float kJw2Stand = 35.0;            // m, max dist jw to stand

namespace fem = flat_earth_math;

std::unordered_map<std::string, AptAirport*> AptAirport::apt_airports_;
quadtree::LLQuadTree<double, AptAirport, AptAirport::kMaxAirportsPerNode> AptAirport::apt_quadtree_(20);  // for fast lookup by position

static bool operator<(const AptStand& a, const AptStand& b) {
    return a.name < b.name;
}

void AptAirport::dump() const {
    LogMsg("Dump of airport: {}", icao_);

    for (auto const& s : stands_)
        LogMsg("'{}', {:.6}, {:.6}, {:.6}, has_jw: {}, code lettter: '{:c}'", s.name, s.lat, s.lon, s.hdgt, s.has_xp12_jw, s.size_code_letter);

#if 0
    for (auto & jw : jetways_)
         LogMsg("{:0.8f}, {:0.8f}, {:.2}, {:0.1f}, end: {:0.8f},{:0.8f}",
                jw.pos.lat, jw.pos.lon, jw.hdgt, jw.length, jw.cabin.lat, jw.cabin.lon);
#endif

    for (auto const& rwy : rwys_) {
        LogMsg("Runway: '{}', {:0.8f}, {:0.8f}, {:0.8f}, {:0.8f}, len: {:0.1f}, width: {:0.1f}", rwy.name, rwy.end1.lat,
               rwy.end1.lon, rwy.end2.lat, rwy.end2.lon, rwy.len, rwy.width);
    }
}

void AptAirport::ComputeBBox() noexcept {
    static constexpr double kDlat = 150.0 / fem::kLat2m;  // 150 m grace distance

    bbox_max_ = {-1000.0, -1000.0};
    bbox_min_ = {+1000.0, +1000.0};

    for (const auto& s : stands_) {
        const double dlon = kDlat * fem::cos_d(s.lat);
        bbox_min_.lon = std::min(bbox_min_.lon, fem::RA(s.lon - dlon));
        bbox_max_.lon = std::max(bbox_max_.lon, fem::RA(s.lon + dlon));
        bbox_min_.lat = std::min(bbox_min_.lat, s.lat - kDlat);
        bbox_max_.lat = std::max(bbox_max_.lat, s.lat + kDlat);
    }

    for (const auto& r : rwys_) {
        const double dlon = kDlat * fem::cos_d(r.end1.lat);
        bbox_min_.lon = std::min(bbox_min_.lon, fem::RA(r.end1.lon - dlon));
        bbox_max_.lon = std::max(bbox_max_.lon, fem::RA(r.end1.lon + dlon));
        bbox_min_.lat = std::min(bbox_min_.lat, r.end1.lat - kDlat);
        bbox_max_.lat = std::max(bbox_max_.lat, r.end1.lat + kDlat);

        bbox_min_.lon = std::min(bbox_min_.lon, fem::RA(r.end2.lon - dlon));
        bbox_max_.lon = std::max(bbox_max_.lon, fem::RA(r.end2.lon + dlon));
        bbox_min_.lat = std::min(bbox_min_.lat, r.end2.lat - kDlat);
        bbox_max_.lat = std::max(bbox_max_.lat, r.end2.lat + kDlat);
    }

    // LogMsg("BBox for airport {}: min: {:0.8f},{:0.8f}, max: {:0.8f},{:0.8f}", icao_, bbox_min_.lat, bbox_min_.lon,
    //     bbox_max_.lat, bbox_max_.lon);
}

// go through apt.dat and collect stands and xp12 jetways
bool AptAirport::ParseAptDat(const std::string& fn, bool placeholder, bool filter_autodgs, std::vector<AptJetway>& jetways,
                             int& total_stands, Scenery* sc) {
    if (apt_airports_.empty()) {
        apt_airports_.reserve(8000);  // avoid too many reallocations
    }

    std::ifstream apt(fn);
    if (apt.fail())
        return false;

    LogMsg("Processing '{}'", fn);
    std::string line;
    line.reserve(2000);  // can be quite long

    bool retval = false;
    AptAirport* arpt = nullptr;
    std::string arpt_name;
    auto jw_start_idx = jetways.size();   // start idx of jetways for the next airport

    // save airport if it meets criteria
    auto save_arpt = [&]() {
        if (arpt == nullptr)
            return;

        assert(!placeholder);    // .. is already taken care of in the file scanner

        // LogMsgDebug("Save ---> '{}', has_twr: {}, stands: {}", arpt->icao_, arpt->has_twr_, arpt->stands_.size());
        bool do_save = (arpt->stands_.size() > 0);
        if (filter_autodgs)
            do_save = do_save && arpt->has_twr_;  // must have twr for autodgs

        if (arpt->has_xp12_jws_) { // with xp12 jetways attached, always save
            if (!do_save) {
                LogMsg("Airport '{}' has XP12 jetways, forced save", arpt->icao_);
            }
            do_save = true;
        }

        if (do_save) {
            // final processing of stands_ vector
            arpt->stands_.shrink_to_fit();
            std::sort(arpt->stands_.begin(), arpt->stands_.end());

            for (auto i = jw_start_idx; i < jetways.size(); i++) {
                auto& jw = jetways[i];
                for (auto& s : arpt->stands_) {
                    fem::Vec2 to_cabin_v = jw.cabin - fem::LLPos(s.lat, s.lon);
                    if (fem::len(to_cabin_v) < kJw2Stand) {
                        // jw must be on the left
                        float to_cabin_a = fem::R2D(std::atan2(to_cabin_v.y, to_cabin_v.x));
                        float rel_a = fem::RA(to_cabin_a - (90.0f - s.hdgt));
                        if (rel_a >= 5.0f) {
                            s.has_xp12_jw = true;
                            jw.stand_name = s.name;
                            jw.arpt_icao = arpt->icao_;
                            break;
                        }
                    }
                }
            }

            arpt->ComputeBBox();  // compute bounding box for this airport

            total_stands += arpt->stands_.size();
            arpt->scenery_ = sc;
            apt_airports_[arpt->icao_] = arpt;
            retval = true;
        } else {
            if (sc) {
                // a specific scenery always shadows the same global airport so we mark it as ignored
                arpt->placeholder_ = true;
                apt_airports_[arpt->icao_] = arpt;
            } else
                delete (arpt);  // from global airport list
        }

        arpt = nullptr;
        arpt_name.clear();
    };

    while (std::getline(apt, line)) {
        // ignore helipads + seaplane bases
        // 17      0 0 0 EKAR [H] South Arne Helideck
        if (line.starts_with("17 ") || line.starts_with("16 ")) {
            save_arpt();
            continue;
        }

        // 1    681 0 0 ENGM Oslo Gardermoen
        if (line.starts_with("1 ")) {
            // LogMsg("{}", line);
            save_arpt();

            trim(line); // some generated apt.dat files have trailing white space

            int ofs;
            sscanf(line.c_str(), "%*d %*d %*d %*d %n", &ofs);
            if (ofs < (int)line.size()) {
                size_t bpos = std::min(line.find(' ', ofs), line.size());
                int len = bpos - ofs;
                arpt_name = line.substr(ofs, len);
            } else {
                arpt_name.clear();
                LogMsg("could not locate airport id '{}'", line);
            }

            jw_start_idx = jetways.size();
            continue;
        }

        if (arpt_name.empty())
            continue;

        // after 1 comes the 1302 block

        // 1302 icao_code ENRM
        if (line.starts_with("1302 icao_code ")) {
            arpt_name = line.substr(15, 4);
            continue;
        }

        if (line.starts_with("1302"))  // ignore
            continue;

        if (arpt == nullptr) {  // after leaving 1302 block ...
            if (arpt_name.length() > 4 || arpt_name.find_first_of("0123456789") != std::string::npos) {
                arpt_name.clear();
                continue;  // can't be an icao airport
            }

            if (apt_airports_.find(arpt_name) == apt_airports_.end()) {
                // does not yet exist
                arpt = new AptAirport(arpt_name);
                if (placeholder) {
                    // LogMsg("Saving '{}' with placeholder", arpt->icao_);
                    arpt->placeholder_ = true;
                    apt_airports_[arpt->icao_] = arpt;
                    arpt = nullptr;
                    arpt_name.clear();
                } else
                    arpt->stands_.reserve(50);
            }
        }

        if (arpt == nullptr)
            continue;

        if (line.starts_with("1054 ") || line.starts_with("54 ")) {
            arpt->has_twr_ = true;
            continue;
        }

        // stand
        // 1300 50.030069 8.557858 159.4 tie_down jets|turboprops|props S403
        if (line.starts_with("1300 ")) {
            trim(line);

            AptStand& st = arpt->stands_.emplace_back();
            int ofs;
            sscanf(line.c_str(), "%*d %lf %lf %f %*s %*s %n", &st.lat, &st.lon, &st.hdgt, &ofs);
            if (ofs < (int)line.size())
                st.name = line.substr(ofs, line.size() - ofs);
            continue;
        }

        // stand meta data
        // 1301 C airline baw afr klm dlh vir sas aza ibe sva ber ryr vlg ezy
        if (line.starts_with("1301 ")) {
            if (!arpt->stands_.empty() && line.length() > 5)
                arpt->stands_.back().size_code_letter = line[5];  // assuming the size code letter is the 6th character in the line
            continue;
        }

        // jetway
        // 1500 60.3161845 24.9597493 234.4 2 1 234.4 16.17 253.2
        if (line.starts_with("1500 ")) {
            arpt->has_xp12_jws_ = true;
            AptJetway& jw = jetways.emplace_back();
            sscanf(line.c_str(), "%*d %lf %lf %f %d %d %*f %f %f", &jw.pos.lat, &jw.pos.lon, &jw.hdgt, &jw.style, &jw.length_code, &jw.length, &jw.cabin_hdgt);
            fem::Vec2 dir{fem::cos_d(90.0f - jw.hdgt), fem::sin_d(90.0f - jw.hdgt)};
            jw.cabin = jw.pos + jw.length * dir;
            continue;
        }

        // jetway override
        // 1501 objects/terminal/jetway2/jetway_2s_3t_14-29.obj
        if (line.starts_with("1501 ")) {
            if (!jetways.empty())
                jetways.back().override_1501 = true;
            continue;
        }

        // runway
        // 100 45.11 1 0 0.25 0 2 0  17 -15.64371363 -056.12159961 0 55 3 0 0 0 35 -15.66223638 -056.11174395 0 62 3 0 0
        // 0
        if (line.starts_with("100 ")) {
            AptRunway& rwy = arpt->rwys_.emplace_back();
            char name1[10], name2[10];
            int n =
                sscanf(line.c_str(), "%*d %f %*d %*d %*f %*d %*d %*d %9s %lf %lf %*f %*f %*d %*d %*d %*d %9s %lf %lf",
                       &rwy.width, name1, &rwy.end1.lat, &rwy.end1.lon, name2, &rwy.end2.lat, &rwy.end2.lon);
            if (n == 7) {
                rwy.name = std::format("{}/{}", name1, name2);
                rwy.cl = rwy.end2 - rwy.end1;  // center line vector
                rwy.len = fem::len(rwy.cl);
                if (rwy.len < 1.0) {
                    LogMsg("Runway '{}' too short: {:0.1f}", rwy.name, rwy.len);
                    continue;
                }
                rwy.cl = (1 / rwy.len) * rwy.cl;  // normalize
            } else
                arpt->rwys_.pop_back();  // remove the invalid runway

            continue;
        }
    }

    save_arpt();
    apt.close();
    return retval;
}

void AptAirport::LoadingFinished() {
    LogMsg("Loaded {} airports, building quadtree ...", apt_airports_.size());
    for (auto it = apt_airports_.begin(); it != apt_airports_.end();) {
        if (!it->second->placeholder_) {
            apt_quadtree_.Insert(it->second);
            ++it;
        } else {
            delete it->second;
            it = apt_airports_.erase(it);
        }
    }
}

const AptAirport* AptAirport::LookupAirport(const std::string& airport_id) {
    const AptAirport* arpt = nullptr;
    auto it = apt_airports_.find(airport_id);
    if (it != apt_airports_.end())
        arpt = it->second;

    if (arpt == nullptr)
        LogMsg("sorry, '{}' is not known airport", airport_id);

    return arpt;
}

// Locate airport from position
const AptAirport *AptAirport::LocateAirport(const fem::LLPos& pos) {
    std::array<dgs::AptAirport*, kMaxAirportsPerNode> found_airports;
    int depth;

    int n_found = apt_quadtree_.Find(pos.lon, pos.lat, found_airports, nullptr, &depth);
    if (n_found == 0) {
        LogMsg("sorry, {:0.8f},{:0.8f} is not on an AptAirport", pos.lat, pos.lon);
        return nullptr;
    }

    if (n_found > 1) {
        LogMsg("warning, {} airports found at {:0.8f},{:0.8f}, taking first one", n_found, pos.lat, pos.lon);
        for (int i = 0; i < n_found; i++) {
            const dgs::AptAirport* a = found_airports[i];
            LogMsg("Found airport '{}' at {:0.8f},{:0.8f}", a->icao_, pos.lat, pos.lon);
        }
    }

    AptAirport* arpt = found_airports[0];
    LogMsg("Found airport '{}' location {:0.8f},{:0.8f}, depth: {}", arpt->icao_, pos.lat, pos.lon, depth);
    return arpt;

#if 0
        // keep in case we want to use runways
        // check if we are on a runway
        for (const auto& r : a->rwys_) {
            fem::Vec2 pos_end1 = pos - r.end1;
            auto proj = pos_end1 * r.cl;
            // LogMsg("proj: {:f}, runway: {}", proj, r.name);
            if (proj < 0.0 || proj > r.len)
                continue;   // not on runway

            float dist = fem::len(pos_end1 - proj * r.cl);
            if (dist < 0.6f * r.width) {   // be gracious with width
                LogMsg("Found runway '{}' '{}' at {:0.8f},{:0.8f}", a->icao_, r.name, pos.lat, pos.lon);
                return a;   // found runway, so this is the airport
            }
        }
#endif
}

} // namespace dgs
