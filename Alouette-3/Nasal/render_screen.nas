# The cockpit screen (fdm/renderviews.py): a click goes round the mirror's camera (render view 0), the tail camera (view 1), the hoist camera (view 2),
# the FLIR turret's thermal camera (view 3, where fgdata has thermal imaging) and a switched-off screen (all views off: dark, and nothing is drawn for
# it, so what the mirror's picture costs in frame rate is back).
# Only the view on show is drawn. Only with a FlightGear that renders views into textures: the screen is hidden in any other, so nothing calls this there.
var enabled = func(n) { return "/sim/rendering/render-views/view[" ~ n ~ "]/enabled"; }

# the FLIR view is there when the render view was built, which needs fgdata's thermal imaging
var flir_there = func { return getprop("/sim/rendering/render-views/view[3]/ready"); }

var cycle = func {
    if (getprop(enabled(1))) {              # tail camera -> hoist camera
        setprop(enabled(1), 0);
        setprop(enabled(2), 1);
    } elsif (getprop(enabled(2))) {         # hoist camera -> FLIR (or off)
        setprop(enabled(2), 0);
        if (flir_there()) {
            setprop(enabled(3), 1);
        } else {
            setprop(enabled(0), 0);
        }
    } elsif (flir_there() and getprop(enabled(3))) {    # FLIR -> off
        setprop(enabled(3), 0);
        setprop(enabled(0), 0);
    } elsif (!getprop(enabled(0))) {        # off -> mirror
        setprop(enabled(0), 1);
    } else {                                # mirror -> tail camera
        setprop(enabled(1), 1);
    }
}

# straight to the FLIR picture (a key): from the FLIR picture to the mirror
var flir = func {
    if (!flir_there())
        return;
    if (getprop(enabled(3))) {
        setprop(enabled(3), 0);
        setprop(enabled(0), 1);
        return;
    }
    foreach (var n; [0, 1, 2])
        setprop(enabled(n), 0);
    setprop(enabled(3), 1);
}
