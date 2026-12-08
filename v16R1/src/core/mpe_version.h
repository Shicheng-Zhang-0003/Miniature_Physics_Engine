#ifndef mpe_version_h
#define mpe_version_h
/* GTK4-PREP: zero GUI headers in core. Version/release freeze were
 * previously in mpe_engine.h (which pulls gtk/gtk.h). Headless code
 * and validation need the version string without the GUI. */
/* Dirty post-V1.6-RC1 development head: tagged release is a3_version_string
 * "v16R1" + a3_release_freeze=1; repo carries post-release changes. */
#define a3_version_string "v16R1-dev"
#define a3_release_freeze 0
#define a3_release_freeze_note "post-V1.6-RC1 dirty development head; previous tagged release v16R1 / V1.6-RC1 2026-11-22"
#endif /* mpe_version_h */
