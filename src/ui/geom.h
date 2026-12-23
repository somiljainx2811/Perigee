// geom.h - the one trivial geometry helper (point-in-rect) shared by
// widgets.h and text_input.h. Split into its own header purely to
// avoid those two headers needing to include each other - a two-line
// file beats a circular include.

#ifndef NOTES_UI_GEOM_H
#define NOTES_UI_GEOM_H

namespace nt::widgets {

inline bool PointInRect(float px, float py, float x, float y, float w, float h) {
    return px >= x && px <= x + w && py >= y && py <= y + h;
}

}  // namespace nt::widgets

#endif  // NOTES_UI_GEOM_H
