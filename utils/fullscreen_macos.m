/*

    Simple Satellite Operations  utils/fullscreen_macos.m

    Full screen for the raylib viewers on macOS. raylib's own
    ToggleFullscreen and ToggleBorderlessWindowed bind the window to the
    monitor there, and GLFW then switches the display to the nearest mode
    it lists -- on a scaled Retina display, a different resolution. The
    viewer instead makes its window borderless and the size of the screen,
    and this hides the menu bar and the Dock over it, which looks the same
    and leaves the display alone.

    Copyright (C) 2026  Johnathan K Burchill  --  GPLv3 or later.
*/

#import <AppKit/AppKit.h>

// Hide the menu bar and the Dock while the viewer is in front (on = 1), or
// show them again (on = 0). The window is kept at the ordinary level and
// among the ordinary windows, so Cmd-Tab still brings another app over it.
void sso_set_fullscreen_presentation(void *nswindow, int on)
{
    // The menu bar may only be hidden along with the Dock.
    [NSApp setPresentationOptions:on ? (NSApplicationPresentationHideDock
                                        | NSApplicationPresentationHideMenuBar)
                                     : NSApplicationPresentationDefault];
    NSWindow *win = (__bridge NSWindow *) nswindow;
    if (win == nil) return;
    [win setCollectionBehavior:NSWindowCollectionBehaviorManaged
                               | NSWindowCollectionBehaviorFullScreenAuxiliary];
    [win setLevel:NSNormalWindowLevel];
}
