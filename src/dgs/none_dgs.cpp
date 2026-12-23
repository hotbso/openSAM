//
//    openSAM: manage DGS and jetways for X Plane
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

#include "dgs.h"

namespace dgs {

// Dummy DGS implementation that does nothing
class NoneDgs : public DGS {
   public:
    void SetMode(Mode) override {}
    void SetPos(const XPLMDrawInfoDouble_t&, float) override {}
    void SetPos(const XPLMDrawInfoDouble_t&) override {}
    void SetGuidanceParams(const GuidanceParams&) override {}
    bool HasEqStatus() const noexcept override { return false; }
    bool isVdgs() const noexcept override { return false; }
    bool isNone() const noexcept override { return true; }
    void UpdateInstance() override {}
};

std::unique_ptr<DGS> CreateNoneDgs(const std::string&) {
    return std::make_unique<NoneDgs>();
}

}  // namespace dgs
