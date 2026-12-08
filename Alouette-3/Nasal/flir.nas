# The FLIR turret on the nose (Models/FLIR; a Teledyne FLIR Star SAFIRE 380-HD: azimuth 360 degrees continuous, elevation +30 to -120 degrees) and its
# thermal camera, render view 3 (fdm/renderviews.py), which the cockpit screen shows as its fourth picture.
#
#   /sim/flir/azimuth-deg      the turret's azimuth, 0 ahead, positive to the right (the model's animation reads it)
#   /sim/flir/elevation-deg    its elevation, 0 level, positive up, -120 the stowed position (the ball turned back down into the slot)
#   /sim/flir/fov-deg          the camera's horizontal field of view: four fields, 30 degrees wide to 1.2 degrees narrow (zoom())
#   /sim/flir/polarity         0 white hot, 1 black hot;   /sim/flir/palette  0 grey, 1 iron, 2 rainbow
#   /sim/flir/equalize, span-k, level-offset-k   the sensor's automatic gain (the thermal-post effect: Models/Effects/RenderView/al3-flir-post.eff)
#
# The camera looks along the turret's line of sight, in the aircraft's frame (it does not follow the horizon). While the screen shows the FLIR picture
# the turret is switched on: it comes out of its stowed position, the keys slew it, and fgdata's thermal imaging keeps the scene's numbers up to date
# (thermal/camera-in-use, Nasal/thermal.nas of fgdata). When the screen shows something else the turret goes back to its stowed position.
#
# Keys (Inputs/key_bindings.xml): Alt+arrows slew, Alt+Shift+Up / Down or Ctrl+E / Ctrl+O zoom in / out, Ctrl+K polarity, Ctrl+F palette, Ctrl+Q ahead / stowed,
# Ctrl+D the FLIR picture on the screen / back to the mirror; Alt+Shift+Right the laser rangefinder, Alt+Shift+Left the symbology (Nasal/flir_symbology.nas).

var P = "/sim/flir/";
var VIEW = "/sim/rendering/render-views/view[3]/";
var THERMAL = "/sim/rendering/hdr/thermal/";
var D2R = math.pi / 180.0;

var FIELDS = [30.0, 10.0, 3.5, 1.2];        # the horizontal field of view of each zoom step, degrees
var SLEW = 40.0;                            # degrees a second at the widest field; slower in proportion to the field, but not under SLEW_MIN
var SLEW_MIN = 4.0;
var EL_MIN = -120.0;
var EL_MAX = 30.0;
var STOWED = -120.0;
var TICK = 0.03;

var slew_az = 0;                            # the key's direction, -1 0 1
var slew_el = 0;
var goal = nil;                             # [azimuth, elevation] the turret is going to by itself (the stowed position, ahead), or nil
var zoom_step = 0;
var timer = nil;
var stow_timer = nil;

var gp = func(name, default) {
    var v = getprop(name);
    return v == nil ? default : v;
}

var is_on = func { return gp(VIEW ~ "enabled", 0) and gp(VIEW ~ "ready", 0); }

# Degrees to the shortest way round: the azimuth's range is (-180, 180]
var wrap = func(a) {
    while (a > 180.0) a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

var step_towards = func(value, goal_value, max_step) {
    var d = goal_value - value;
    if (math.abs(d) <= max_step)
        return goal_value;
    return value + (d > 0 ? max_step : -max_step);
}

# The camera: the line of sight in the aircraft's frame (x ahead, y right, z up) as the render view's heading (positive turns left), pitch and roll. The
# picture stays upright (a turret turns its image over at the nadir), so past -90 degrees of elevation the view looks aft and down with the horizon up.
var aim = func {
    var az = gp(P ~ "azimuth-deg", 0.0) * D2R;
    var el = gp(P ~ "elevation-deg", 0.0) * D2R;
    var ahead = math.cos(el) * math.cos(az);
    var right = math.cos(el) * math.sin(az);
    var up = math.sin(el);
    setprop(VIEW ~ "camera/heading-deg", -math.atan2(right, ahead) / D2R);
    setprop(VIEW ~ "camera/pitch-deg", math.asin(math.clamp(up, -1.0, 1.0)) / D2R);
    setprop(VIEW ~ "camera/roll-deg", 0.0);
    setprop(VIEW ~ "camera/fov-deg", gp(P ~ "fov-deg", FIELDS[0]));
}

var rate = func { return math.max(SLEW * gp(P ~ "fov-deg", FIELDS[0]) / FIELDS[0], SLEW_MIN); }

var last = nil;

var tick = func {
    # the time since the last tick (a frame can take longer than the timer's interval): the turret's speed is in degrees a second
    var now = systime();
    var dt = last == nil ? TICK : math.clamp(now - last, 0.0, 0.2);
    last = now;
    var az = gp(P ~ "azimuth-deg", 0.0);
    var el = gp(P ~ "elevation-deg", 0.0);
    var old_az = az;
    var old_el = el;
    if (goal != nil) {
        az = step_towards(az, az + wrap(goal[0] - az), SLEW * dt);
        el = step_towards(el, goal[1], SLEW * dt);
        if (math.abs(wrap(goal[0] - az)) < 1e-6 and el == goal[1])
            goal = nil;
    } elsif (slew_az != 0 or slew_el != 0) {
        az += slew_az * rate() * dt;
        el = math.clamp(el + slew_el * rate() * dt, EL_MIN, EL_MAX);
    }
    az = wrap(az);
    if (az != old_az)
        setprop(P ~ "azimuth-deg", az);
    if (el != old_el)
        setprop(P ~ "elevation-deg", el);
    if (is_on())
        aim();
}

# The keys. Slewing moves the turret only while it is switched on (the screen shows the FLIR picture)
var slew = func(daz, del) {
    if (!is_on())
        return;
    goal = nil;
    slew_az = daz;
    slew_el = del;
}

var release = func {
    slew_az = 0;
    slew_el = 0;
}

# one field narrower (dir 1) or wider (-1). A held key repeats (the arrow keys are repeatable), so it steps at most once in ZOOM_HOLD
# seconds; the new field shows in a popup, as FlightGear's own x / X zoom does for the view.
var ZOOM_HOLD = 0.25;
var last_zoom = 0;

var zoom = func(dir) {
    if (!is_on())
        return;
    var now = systime();
    if (now - last_zoom < ZOOM_HOLD)
        return;
    last_zoom = now;
    zoom_step = math.clamp(zoom_step + dir, 0, size(FIELDS) - 1);
    setprop(P ~ "fov-deg", FIELDS[zoom_step]);
    gui.popupTip(sprintf("FLIR FOV: %.1f°", FIELDS[zoom_step]));
}

var polarity = func { setprop(P ~ "polarity", 1 - gp(P ~ "polarity", 0)); }
var palette = func { setprop(P ~ "palette", math.mod(gp(P ~ "palette", 0) + 1, 3)); }

# ahead and level, or, when it is there already, back into the stowed position
var home = func {
    if (!is_on())
        return;
    release();
    var there = math.abs(gp(P ~ "azimuth-deg", 0.0)) < 0.5 and math.abs(gp(P ~ "elevation-deg", 0.0)) < 0.5;
    goal = there ? [0.0, STOWED] : [0.0, 0.0];
}

var stow = func { goal = [0.0, STOWED]; release(); }

# the turret's mode, as the symbology names it (Nasal/flir_symbology.nas): going to or in the stowed position, going ahead, or the keys' rate
var mode_name = func {
    if (goal != nil)
        return goal[1] == STOWED ? "STOW" : "FWD";
    return gp(P ~ "elevation-deg", 0.0) <= STOWED + 0.5 ? "STOW" : "RATE";
}

# The screen shows the FLIR picture or it does not: the turret comes out, or after a moment goes back in
var switched = func(n) {
    var on = gp(VIEW ~ "enabled", 0);
    setprop(THERMAL ~ "camera-in-use", on ? 1 : 0);
    if (stow_timer != nil)
        stow_timer.stop();
    if (on) {
        release();
        if (gp(P ~ "elevation-deg", 0.0) < -100.0)
            goal = [0.0, 0.0];
        aim();
    } else {
        if (stow_timer == nil) {
            stow_timer = maketimer(2.0, stow);
            stow_timer.singleShot = 1;
        }
        stow_timer.start();
    }
}

# the screen: the FLIR picture, or the mirror again
var screen = func { al3screen.flir(); }

var init = func {
    foreach (var d; [[P ~ "azimuth-deg", 0.0], [P ~ "elevation-deg", STOWED], [P ~ "fov-deg", FIELDS[0]], [P ~ "polarity", 0], [P ~ "palette", 0],
              [P ~ "equalize", 0.7], [P ~ "span-k", 24.0], [P ~ "level-offset-k", 0.0]])
        if (getprop(d[0]) == nil)
            setprop(d[0], d[1]);
    setlistener(VIEW ~ "enabled", switched, 1, 0);
    timer = maketimer(TICK, tick);
    timer.start();
}

settimer(init, 0);
