"""Keep the newest RoboDK view in a JPEG for a dashboard. Reads the screen, sends RoboDK nothing.

RoboDK's own camera snapshots crashed it (2026-12-22), so this copies the window instead.
Needs an X11 desktop and the system Python: python3-gi, gir1.2-wnck-3.0.
"""
import argparse
from pathlib import Path
from time import monotonic, sleep

SHAPE = 16/9
TOP, BOTTOM = .14, .04      # menu and toolbar, status bar: shares of the window height set by arrange()
WINDOW = 1.46               # width/height that leaves a 16:9 view between them


def crop(width, height):
    """Largest centred 16:9 part of the 3D view as x, y, width, height."""
    y, tall = round(height*TOP), height*(1-TOP-BOTTOM)
    w = min(width, tall*SHAPE)
    h = w/SHAPE
    return round((width-w)/2), round(y+(tall-h)/2), int(w), int(h)


def save(path, data):
    """Replace the picture in one step, so a reader never sees half a frame."""
    part = path.with_name('.'+path.name+'.part')
    part.write_bytes(data)
    part.replace(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('picture', type=Path, metavar='JPG')
    parser.add_argument('--width', type=int, default=1280, help='Picture width in pixels')
    parser.add_argument('--period', type=float, default=.2, help='Seconds between pictures')
    parser.add_argument('--keep-window', action='store_true', help='Do not resize the RoboDK window at the start')
    args = parser.parse_args(argv)
    if (args.picture.suffix.lower() != '.jpg' or not args.picture.parent.is_dir()
            or not 160 <= args.width <= 3840 or not .05 <= args.period <= 1.):
        parser.error('Expected a .jpg in an existing folder, width 160 to 3840, period 0.05 to 1')

    import gi
    for name, version in (('Wnck', '3.0'), ('Gdk', '3.0'), ('GdkX11', '3.0'), ('Gtk', '3.0')):
        gi.require_version(name, version)
    from gi.repository import Gdk, GdkX11, GLib, Gtk, Wnck

    def arrange(window):
        area = window.get_screen().get_active_workspace()
        height = int(min(area.get_height()*.9, area.get_width()*.9/WINDOW))
        window.unmaximize()
        mask = Wnck.WindowMoveResizeMask
        window.set_geometry(Wnck.WindowGravity.STATIC, mask.WIDTH | mask.HEIGHT, 0, 0, int(height*WINDOW), height)

    screen, display = Wnck.Screen.get_default(), Gdk.Display.get_default()
    if screen is None or not isinstance(display, GdkX11.X11Display):
        parser.error('No X11 desktop')
    arranged, said = None, ''
    try:
        while True:
            start = monotonic()
            while Gtk.events_pending():
                Gtk.main_iteration()
            window = next((w for w in screen.get_windows() if w.get_name().startswith('RoboDK - ')), None)
            state = 'no RoboDK window' if window is None else 'minimized' if window.is_minimized() else 'on'
            if state == 'on':
                if arranged != window.get_xid():
                    arranged = window.get_xid()
                    if not args.keep_window:
                        arrange(window)
                        sleep(.5)
                        continue
                try:
                    source = GdkX11.X11Window.foreign_new_for_display(display, arranged)
                    shot = Gdk.pixbuf_get_from_window(source, *crop(source.get_width(), source.get_height()))
                    shot = shot.scale_simple(args.width, round(args.width/SHAPE), 2)
                    save(args.picture, shot.save_to_bufferv('jpeg', ['quality'], ['82'])[1])
                except (AttributeError, TypeError, GLib.Error):     # closed between the two calls
                    state = 'window gone'
            if state != said:
                said = state
                print('RoboDK picture: '+state, flush=True)
            sleep(max(.02, args.period-(monotonic()-start)))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
