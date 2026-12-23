//
//    openSAM: manage DGS and jetways for X Plane
//
//    Copyright (C) 2026  Holger Teutsch
//
//      based on example code from imgui4xp by William Good
//      published under MIT license, see README.html for details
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

#include <string>
#include <vector>
#include <format>

#include "XPLMDisplay.h"
#include "XPLMProcessing.h"

#include "imgui.h"
#include "ImgWindow.h"

#include "opensam.h"
#include "autodgs_airport.h"
#include "os_airport.h"
#include "jwctrl.h"
#include "my_plane.h"
#include "seasons.h"
#include "os_anim.h"
#include "scenery.h"
#include "version.h"

#include "ui.h"
#include "opensam.h"
#include "adgs_editor.h"
#include "log_msg.h"

#include "fa-solid-900.inc"
#include "IconsFontAwesome5.h"

static constexpr int kWinWidth = 400;
static constexpr int kWinHeight = 450;
static constexpr int kWinPad = 75;

ImFont* std_font, *mono_font, *symbol_font;

std::unique_ptr<ImgWindow> ui;

// Our own class defining our own UI
class Ui : public ImgWindow {
    int arpt_seqno_ = 0;                  // for detecting changes in the airport data
    std::vector<std::string> lb_stands_;  // for the listbox content
    int lb_item_ = -1;                    // for the listbox selection

    bool jw_selected_[kNearJwLimit][kMaxDoor] = {};
    int nearest_jws_seqno_ = 0;  // for detecting changes in the nearest jetway list by the UI

    bool manage_xp12_jws_changed_ = false;  // to detect if the "Manage XP12 Jetways" checkbox has been changed
    bool auto_enable_mp_changed_ = false;  // to detect if the "Auto Enable MP" checkbox has been changed

    // Main function: creates the window's UI
    void BuildInterface() override;

   public:
    Ui(int left, int top, int right, int bot);
    ~Ui() override;
};

void CreateUi() {
    if (prefs.ui_left == -1) {
        LogMsg("Creating UI window with default geometry");
        int sc_left, sc_top;
        XPLMGetScreenBoundsGlobal(&sc_left, &sc_top, nullptr, nullptr);

        prefs.ui_left = sc_left + kWinPad;
        prefs.ui_right = prefs.ui_left + kWinWidth;
        prefs.ui_top = sc_top - kWinPad;
        prefs.ui_bottom = prefs.ui_top - kWinHeight;
    } else
        LogMsg("Creating UI window with geometry {},{},{},{}", prefs.ui_left, prefs.ui_top, prefs.ui_right, prefs.ui_bottom);

    ui = std::make_unique<Ui>(prefs.ui_left, prefs.ui_top, prefs.ui_right, prefs.ui_bottom);
}

void UiLoadFonts() {
    ImFontAtlas* atlas = ImgWindow::GetSharedFontAtlas();
    if (!atlas) {
        LogMsg("UiLoadFonts: shared font atlas is not initialized");
        return;
    }

    // load from X-Plane's default font directory
    std_font = atlas->AddFontFromFileTTF("./Resources/fonts/DejaVuSans.ttf");
    if (std_font == nullptr) {
        LogMsg("Failed to load font DejaVuSans from file, falling back to default font");
    }

    mono_font = atlas->AddFontFromFileTTF("./Resources/fonts/DejaVuSansMono.ttf");
    if (mono_font == nullptr) {
        LogMsg("Failed to load font DejaVuSansMono from file, falling back to default font");
    }

    symbol_font =
        atlas->AddFontFromMemoryCompressedTTF(fa_solid_900_compressed_data, fa_solid_900_compressed_size);
}

///////////////////////////////////////////////////////////////////////////////////////////
Ui::Ui(int left, int top, int right, int bot)
    : ImgWindow(left, top, right, bot, xplm_WindowDecorationRoundRectangle, xplm_WindowLayerFloatingWindows) {

    ImGuiStyle& style = ImGui::GetStyle();
    style.FontSizeBase = kFontSize;

    SetWindowTitle("openSAM " VERSION);
    SetWindowResizingLimits(100, 100, 1024, 1024);
    SetVisible(true);
}

Ui::~Ui() {
    GetWindowGeometry(prefs.ui_left, prefs.ui_top, prefs.ui_right, prefs.ui_bottom);  // save geometry for next time
}

void Ui::BuildInterface() {
    if (ImGui::TreeNode("Settings")) {
        //--------------------------------------------------
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextUnformatted("Default VDGS for standard airports:");

        AdgsStand::DgsType current_vdgs_type = prefs.default_vdgs_type;
        if (ImGui::RadioButton("Safedock T2-24", prefs.default_vdgs_type == AdgsStand::kVdgsSafedock_T2_24))
            prefs.default_vdgs_type = AdgsStand::kVdgsSafedock_T2_24;

        if (ImGui::RadioButton("Safedock-X", prefs.default_vdgs_type == AdgsStand::kVdgsSafedock_X))
            prefs.default_vdgs_type = AdgsStand::kVdgsSafedock_X;

        if (prefs.default_vdgs_type != current_vdgs_type)
            LogMsg("Default VDGS type changed to {}", prefs.default_vdgs_type);

        //--------------------------------------------------
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::TextUnformatted("Manage XP12 Jetways:");
        ImGui::SameLine();
        if (ImGui::Checkbox("##manage_xp12_jetways", &prefs.manage_xp12_jetways)) {
            LogMsg("Manage XP12 Jetways changed to {}", prefs.manage_xp12_jetways);
            manage_xp12_jws_changed_ = true;
            SavePrefs();
        }

        if (manage_xp12_jws_changed_)
            ImGui::TextUnformatted("You must restart X-Plane now to activate this setting!!");

        //--------------------------------------------------
        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
        ImGui::TextUnformatted("(Try to) Auto Enable Multiplayer Support (after 20 seconds):");
        ImGui::SameLine();
        if (ImGui::Checkbox("##auto_enable_mp", &prefs.auto_enable_mp)) {
            LogMsg("Auto Enable MP changed to {}", prefs.auto_enable_mp);
            auto_enable_mp_changed_ = true;
            SavePrefs();
        }

        if (prefs.auto_enable_mp && auto_enable_mp_changed_)
            ImGui::TextUnformatted("Option will take effect after the next restart of X-Plane");

        //--------------------------------------------------
        ImGui::Spacing();
        ImGui::Separator();
        int radio = Seasons::auto_season ? 4 : Seasons::season;
        ImGui::TextUnformatted("SAM legacy Season: ");
        ImGui::SameLine();
        if (ImGui::RadioButton("Auto", radio == 4))
            radio = 4;

        if (ImGui::RadioButton("Spring", radio == 0))
            radio = 0;
        ImGui::SameLine();
        if (ImGui::RadioButton("Summer", radio == 1))
            radio = 1;
        ImGui::SameLine();
        if (ImGui::RadioButton("Autumn", radio == 2))
            radio = 2;
        ImGui::SameLine();
        if (ImGui::RadioButton("Winter", radio == 3))
            radio = 3;

        if (radio == 4) {
            Seasons::auto_season = true;
        } else {
            Seasons::auto_season = false;
            Seasons::season = radio;
        }

        ImGui::TreePop();
    }

    //--------------------------------------------------
    if (anim_sc && anim_sc->sam_anims_.size()) {
        if (ImGui::TreeNode("Remote Control")) {
            ImGui::Spacing();
            ImGui::Separator();

            for (auto& anim : anim_sc->sam_anims_) {
                bool on = anim.is_on();
                if (ImGui::Checkbox(anim.ui_line.c_str(), &on)) {
                    anim.SetState(on);
                    LogMsg("Animation '{}' state changed to {}", anim.ui_line, on ? "ON" : "OFF");
                }
            }

            ImGui::TreePop();
        }
    }

    //--------------------------------------------------
    ImGui::Spacing();
    ImGui::Separator(); ImGui::Separator();
    ImGui::Spacing();

    dgs::Airport* dgs_arpt = nullptr;
    float col_2 = ImGui::GetCursorPosX() + 0.6f * kFontSize * 16.0f;

    if (adgs_arpt) {
        dgs_arpt = adgs_arpt.get();
        ImGui::TextUnformatted("AutoDGS Airport:");
        ImGui::SameLine();
        ImGui::SetCursorPosX(col_2);
        ImGui::Text("'%s'", dgs_arpt->name().c_str());
    } else if (os_arpt) {
        dgs_arpt = os_arpt.get();
        const char* xp12_jw_str = os_arpt->has_xp12_jws() ? ", has (some) XP12 default jetways" : "";
        ImGui::TextUnformatted("SAM Airport:");
        ImGui::SameLine();
        ImGui::SetCursorPosX(col_2);
        ImGui::Text("'%s'%s", dgs_arpt->name().c_str(), xp12_jw_str);
    } else {
        ImGui::Text("No airport loaded");
        return;
    }

    assert(dgs_arpt);

    if (arpt_seqno_ != dgs_arpt->seqno_) {
        // Airport data has changed since last time, so we update the listbox content.
        // We do this once because it generates a lot of allocations and may be costly per frame.
        lb_stands_.clear();
        lb_stands_.reserve(dgs_arpt->nstands() + 1);
        lb_stands_.push_back("<automatic>");  // first entry is always "<automatic>"

        // for AutoDGS we add the DGS type
        if (adgs_arpt) {
            for (int i = 0; i < dgs_arpt->nstands(); i++) {
                auto sp = adgs_arpt->GetStandParams(i);

                char type;
                if (sp.dgs_type == AdgsStand::kDgsNone)
                    type = 'N';
                else if (sp.dgs_type == AdgsStand::kMarshaller)
                    type = 'M';
                else
                    type = 'V';

                std::string label = std::format("{} {:15} {}", type, sp.name, sp.size_code_letter);
                if (sp.has_xp12_jw)
                    label += " / Jetway";

                lb_stands_.push_back(std::move(label));
            }
        } else {
            for (int i = 0; i < dgs_arpt->nstands(); i++)
                lb_stands_.push_back(dgs_arpt->stand(i).name());
        }
        arpt_seqno_ = dgs_arpt->seqno_;
    }

    ImGui::Spacing();
    if (editor_active) {
        ImGui::TextUnformatted("Edit mode is ON");
        return;
    }

    ImGui::TextUnformatted("DGS state:");
    ImGui::SameLine();
    ImGui::SetCursorPosX(col_2);
    ImVec4 red = ImColor(255, 0, 0, 255);
    ImGui::PushStyleColor(ImGuiCol_Text, red);
    ImGui::TextUnformatted(dgs_arpt->state_str());
    ImGui::PopStyleColor();

    if (dgs_arpt->state() == dgs::Airport::kIdle) {
        int pax_no = my_plane->PaxNo();
        if (pax_no > 0) {
            ImGui::SameLine();
            ImGui::Text("  (Pax on board: %d)", pax_no);
        }
    }

    int as = dgs_arpt->active_stand();
    int ss = dgs_arpt->selected_stand();
    if (as >= 0) {
        const auto& stand = dgs_arpt->stand(as);
        ImGui::TextUnformatted("Active stand:");
        ImGui::SameLine();
        ImGui::SetCursorPosX(col_2);
        ImGui::Text("'%s'", stand.name().c_str());
    }

    if (ss >= 0 && ss != as) {
        const auto& stand = dgs_arpt->stand(ss);
        ImGui::TextUnformatted("Selected stand:");
        ImGui::SameLine();
        ImGui::SetCursorPosX(col_2);
        ImGui::Text("'%s'", stand.name().c_str());
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    if (dgs_arpt->state() == dgs::Airport::kIdle && my_plane->beacon_on()) {
        if (ImGui::Button("Set mode ARRIVAL"))
            dgs_arpt->SetArrival();
        return;
    }

    // for AutoDGS we have additional buttons to interact with the DGS
    // show them as long as we have an active stand
    if (adgs_arpt && as >= 0) {
        auto sp = adgs_arpt->GetStandParams(as);
        if (sp.dgs_type > AdgsStand::kDgsNone) {
            int idx = as + 1;                                            // +1 due to "<automatic>"
            lb_stands_[idx][0] = (sp.dgs_type == AdgsStand::kMarshaller ? 'M' : 'V');  // set current indicator

            AdgsStand::DgsType new_dgs_type = sp.dgs_type;

            ImGui::Columns(2);  // 2 columns: one for the radio buttons, one for the "Move closer" button
            if (ImGui::RadioButton("Marshaller", new_dgs_type == AdgsStand::kMarshaller))
                new_dgs_type = AdgsStand::kMarshaller;

            ImGui::NextColumn();  // column 2 for the button
            if (ImGui::Button("Move closer"))
                adgs_arpt->DgsMoveCloser();

            ImGui::NextColumn();  // column 1 for the radio button
            if (ImGui::RadioButton("VDGS", new_dgs_type != AdgsStand::kMarshaller))
                new_dgs_type = AdgsStand::kDefaultVDGS;

            ImGui::Columns();

            if (new_dgs_type != sp.dgs_type) {
                LogMsg("New DGS type {} for active stand index {}", new_dgs_type, as);
                adgs_arpt->SetDgsType(new_dgs_type);
            }
        }
    }

    if (dgs::Airport::kArrival <= dgs_arpt->state() && dgs_arpt->state() <= dgs::Airport::kBad) {
        lb_item_ = dgs_arpt->selected_stand() + 1;  // +1 due to "<automatic>"

        int height = ImGui::GetContentRegionAvail().y;
        if (os_arpt)
            height -= ImGui::GetTextLineHeightWithSpacing();  // jw selection is below the stand listbox

        if (ImGui::BeginListBox("##Stands", ImVec2(-FLT_MIN, height))) {
            ImGui::PushFont(mono_font, 0.0f);
            for (int i = 0; i < (int)lb_stands_.size(); i++) {
                ImGui::PushID(i);  // ensure unique ID for each selectable item, stand names may not be unique
                const bool is_selected = (lb_item_ == i);

                // Render the selectable item
                if (ImGui::Selectable(lb_stands_[i].c_str(), is_selected)) {
                    if (lb_stands_[i][0] != 'N') {  // Can't select NoneDgs
                        lb_item_ = i;  // Update selection state on click
                        int new_selected_stand_ = i - 1;    // -1 due to <automatic>
                        LogMsg("Setting selected stand to {}", new_selected_stand_);
                        dgs_arpt->SetSelectedStand(new_selected_stand_);
                    }
                }

                // Set the initial focus when opening the combo/listbox (optional)
                if (is_selected)
                    ImGui::SetItemDefaultFocus();

                ImGui::PopID();
            }
            ImGui::PopFont();
            ImGui::EndListBox();
        }
    }

    if (my_plane->nearest_jws_.empty())
        return;

    // openSAM managed jetways UI
    bool jw_auto_mode = my_plane->auto_mode();

    ImGui::TextUnformatted("Jetway selection mode:");
    ImGui::SameLine();
    if (ImGui::RadioButton("Automatic", jw_auto_mode))
        jw_auto_mode = true;

    ImGui::SameLine();
    if (ImGui::RadioButton("Manual", !jw_auto_mode))
        jw_auto_mode = false;

    if (jw_auto_mode != my_plane->auto_mode()) {
        LogMsg("Setting automatic jetway selection to {}", jw_auto_mode ? "ON" : "OFF");
        my_plane->AutoModeSet(jw_auto_mode);
    }

    if (my_plane->state() == OsPlane::kSelectJws) {
        if (nearest_jws_seqno_ != my_plane->nearest_jws_seqno_) {
            // nearest jetway list has changed since last time, so we reset the selection
            memset(jw_selected_, 0, sizeof(jw_selected_));
            nearest_jws_seqno_ = my_plane->nearest_jws_seqno_;
        }

        int n_jws = my_plane->nearest_jws_.size();
        int n_doors = my_plane->door_info_.size();

        ImGui::Spacing();
        ImGui::Columns(n_doors + 1);
        ImGui::NextColumn();
        for (int d = 0; d < n_doors; d++) {
            ImGui::Text("Door %d", d + 1);
            ImGui::NextColumn();
        }
        ImGui::Separator();
        int id = 0;
        for (int j = 0; j < n_jws; j++) {
            ImGui::TextUnformatted(my_plane->nearest_jws_[j].name().c_str());
            ImGui::NextColumn();
            for (int d = 0; d < n_doors; d++) {
                ImGui::PushID(id++);  // ensure unique ID for each checkbox
                bool selected = jw_selected_[j][d];
                if (ImGui::Checkbox("", &selected)) {
                    // Can't override constraints
                    if (selected) {
                        my_plane->nearest_jws_[j].SetupForDoor(my_plane->door_info_[d]);
                        if (!my_plane->nearest_jws_[j].CheckConstraints())
                            selected = false;
                    }

                    jw_selected_[j][d] = selected;
                    LogMsg("JW {} door {} selection changed to {}", j + 1, d + 1,
                           jw_selected_[j][d] ? "SELECTED" : "DESELECTED");

                    if (selected) {
                        for (int d1 = 0; d1 < n_doors; d1++)
                            if (d1 != d)
                                jw_selected_[j][d1] = false;  // only one door can be selected per JW

                        for (int j1 = 0; j1 < n_jws; j1++)
                            if (j1 != j)
                                jw_selected_[j1][d] = false;  // only one JW can be selected per door
                    }
                }
                ImGui::PopID();
                ImGui::NextColumn();
            }
        }
        ImGui::Columns();

        ImGui::Separator();
        ImGui::Spacing();
        bool have_selection = false;
        for (int i = 0; i < n_doors; i++) {
            for (int j = 0; j < n_jws; j++) {
                if (jw_selected_[j][i]) {
                    have_selection = true;
                    break;
                }
            }
        }

        if (have_selection) {
            if (ImGui::Button("Dock")) {
                // make selected jetways active for docking, and fire a docking request.
                int jw_map[kMaxDoor];
                my_plane->active_jws_.clear();
                for (int i = 0; i < n_doors; i++) {
                    jw_map[i] = -1;
                    for (int j = 0; j < n_jws; j++) {
                        if (jw_selected_[j][i]) {
                            jw_map[i] = j;
                            break;
                        }
                    }
                }
                my_plane->InstallDoorJwMap(jw_map);
                my_plane->dock_requested_ = true;
            }
        }
    } else if (my_plane->state() == OsPlane::kCanDock) {
        int n_jws = my_plane->nearest_jws_.size();
        int n_doors = my_plane->door_info_.size();

        ImGui::Spacing();
        ImGui::Columns(n_doors + 1);
        ImGui::NextColumn();
        for (int d = 0; d < n_doors; d++) {
            ImGui::Text("Door %d", d + 1);
            ImGui::NextColumn();
        }
        ImGui::Separator();
        for (int j = 0; j < n_jws; j++) {
            ImGui::TextUnformatted(my_plane->nearest_jws_[j].name().c_str());
            ImGui::NextColumn();
            for (int d = 0; d < n_doors; d++) {
                for (int ajw_idx : my_plane->active_jws_) {
                    if (ajw_idx == j && my_plane->nearest_jws_[j].door_ == d) {
                        ImGui::PushFont(symbol_font, 0.0f);
                        ImGui::TextUnformatted((const char*)ICON_FA_CHECK);
                        ImGui::PopFont();
                        ImGui::SameLine();
                        break;
                    }
                }
                ImGui::NextColumn();
            }
        }
        ImGui::Columns();

        ImGui::Separator();
        ImGui::Spacing();

        if (ImGui::Button("Dock"))
            my_plane->dock_requested_ = true;
    } else if (my_plane->state() == OsPlane::kCantDock) {
        ImGui::TextUnformatted("Cannot dock: no suitable jetways found!");
    } else if (my_plane->state() == OsPlane::kDocking) {
        ImGui::TextUnformatted("Docking in progress...");
    } else if (my_plane->state() == OsPlane::kUndocking) {
        ImGui::TextUnformatted("Undocking in progress...");
    } else if (my_plane->state() == OsPlane::kDocked) {
        if (ImGui::Button("Undock"))
            my_plane->undock_requested_ = true;
    }
}
