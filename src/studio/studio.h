// studio/studio.h - the application shell ("Perigee").
#pragma once
#include <memory>
#include <vector>

#include "studio/editor.h"

namespace nt::studio {

class Studio {
public:
    theme::ThemeState theme;
    std::function<void(const std::string&)> copy;
    std::unique_ptr<sc::Mission> mission;
    Shared sh;
    Ui ui;
    std::vector<std::unique_ptr<Workspace>> ws;
    int cur = 0;
    int cursor() const { return sh.cursor; }

    Studio();
    void Init(UiRenderer& r, const std::string& layout_path);
    void Save();
    void Frame(UiRenderer& r, const UiInput& in, double wheel, float dt);
    void Char(unsigned int cp) { ui.OnChar(cp); }
    void Key(int key, int mods);
    void ResetLayouts();

    // screenshot / test automation hooks
    bool auto_run = true;

private:
    void BuildPresets();
    void TopBar(const Rect& bar);
    void StatusBar(const Rect& bar);
    void DrawArea(Workspace& w, Node* leaf, bool maximized);
    void DrawTree(Workspace& w, Node* n);
    void HandleDividers(Workspace& w);
    void HandleDock(Workspace& w, const Rect& region);
    void TrackTrail();

    std::string path_;
    Rect region_;
    // interaction state
    Node* drag_div_ = nullptr;
    int dock_area_ = -1;
    bool dock_started_ = false;
    float dock_x0_ = 0, dock_y0_ = 0;
    int hover_area_ = -1;
    float fps_acc_ = 0; int fps_n_ = 0;
    bool menu_layout_ = false;
    float autosave_t_ = 0;
    // structural edits requested while drawing are applied after the frame (the tree must not change mid-traversal)
    enum class Op { None, SplitV, SplitH, Close } pending_op_ = Op::None;
    int pending_area_ = -1;
    void ApplyPending(Workspace& w);
};

}  // namespace nt::studio
