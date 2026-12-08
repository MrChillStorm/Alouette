# The FLIR screen's symbology: the green overlay a Star SAFIRE HD lays on its video. Positions and sizes are measured on two 1920 x 1080
# frames of a real one's video and scaled to this 1024 x 768 Canvas (the cockpit screen is 4:3: things keep their distance from the edge they
# sit at, or from the middle). The Canvas is placed on texture unit 3 of the screen's FLIR technique (fdm/renderviews.py), and
# Shaders/HDR/render-view.frag lays it over the thermal picture. Part of al3flir: loaded after Nasal/flir.nas, whose names it uses.
#
#   top left      the aircraft: position, ground speed, true heading, altitude above sea level; the date and time (UTC); the north arrow
#   top middle    the line of sight's true bearing on a compass tape
#   top right     the ground point under the crosshair (the terrain along the line of sight; the target's speed and heading are a
#                 tracker's, none here); the laser rangefinder's last return
#   middle        the crosshair
#   bottom left   the lasers; the sensor (polarity, palette, focus, exposure); the zoom between the wide and narrow ends with the picture's
#                 width at the ground point; the elevation dial (0 level, the arc from straight up round to straight back)
#   bottom right  the azimuth dial (0 the nose, clockwise); the turret's mode
#
#   /sim/flir/symbology   shown or not (Alt+Shift+Left); Alt+Shift+Right fires the laser rangefinder

var SYM_W = 1024;
var SYM_H = 768;
var S = SYM_H / 1080;                       # this Canvas's pixels for one of the reference's
var at_left = func(x) { return x * S; }     # the reference's x, for things at the left edge ...
var at_right = func(x) { return SYM_W - (1920 - x) * S; }
var at_middle = func(x) { return SYM_W / 2 + (x - 960) * S; }
var at_y = func(y) { return y * S; }

var GREEN = [0.25, 0.95, 0.25];
var RED = [0.95, 0.15, 0.10];
var FONT = "B612/B612Mono-Bold.ttf";        # cap height 0.75 em, advance 0.65 em; the reference's capitals are 18.5 px high, 15 px apart
var FONT_SIZE = 24.7 * S;
var FONT_ASPECT = 1 / 0.94;                 # (OSG's aspect is the height over the width: this narrows the font to the reference's 15 px)
var LINE = 29.3 * S;                        # line pitch
var CHAR = 15.0 * S;                        # character advance
var STROKE = 2.2;

var BALL = [2.95, 0.26, 0.655];             # the ball's centre from the aircraft's reference point, body axes (x ahead, y right, z down)
var GEO_RANGE = 40000.0;                    # metres: how far the ground point is looked for along the line of sight
var LRF_RANGE = 25000.0;                    # the laser rangefinder's range (datasheet)
var SYM_TICK = 0.05;

var cv = nil;
var root = nil;
var sym_timer = nil;
var place_timer = nil;
var lrf = nil;                              # the laser's last return: a ground point, or {none: 1}
var parts = {};

# ------------------------------------------------------------------------------------------------ drawing helpers

var text = func(x, y, align, colour = nil) {
    var t = root.createChild("text").setFont(FONT).setFontSize(FONT_SIZE, FONT_ASPECT).setAlignment(align)
                .setColor(colour == nil ? GREEN : colour).setTranslation(x, y);
    t._shown = nil;
    return t;
}

# set a text only when it changed: the Canvas draws again whenever an element changes
var put = func(t, s) {
    if (t._shown != s) {
        t._shown = s;
        t.setText(s);
    }
}

var path = func {
    return root.createChild("path").setStrokeLineWidth(STROKE).setColor(GREEN);
}

var line = func(p, x0, y0, x1, y1) { p.moveTo(x0, y0).lineTo(x1, y1); }

# characters, not bytes (the degree sign is two)
var chars = func(s) {
    var n = 0;
    for (var i = 0; i < size(s); i += 1)
        if (s[i] < 128 or s[i] >= 192)          # not a UTF-8 continuation byte
            n += 1;
    return n;
}

var spaces = func(n) {
    var s = "";
    for (var i = 0; i < n; i += 1)
        s ~= " ";
    return s;
}

var deg_lat = func(v) { return sprintf("%.5f° %s", math.abs(v), v >= 0 ? "N" : "S"); }
var deg_lon = func(v) { return sprintf("%.5f° %s", math.abs(v), v >= 0 ? "E" : "W"); }

# a latitude at the left and a longitude at the right of a 28-character line, as the reference sets them
var lat_lon = func(lat, lon) {
    var a = deg_lat(lat);
    var b = deg_lon(lon);
    return a ~ spaces(math.max(28 - chars(a) - chars(b), 1)) ~ b;
}

var wrap180 = func(a) { return math.mod(a + 180.0, 360.0) - 180.0; }

# ------------------------------------------------------------------------------------------------ the line of sight

# the turret's line of sight: where it starts (Cartesian, earth-fixed) and which way it goes (a unit vector there)
var sight = func {
    var az = gp(P ~ "azimuth-deg", 0.0) * D2R;
    var el = gp(P ~ "elevation-deg", 0.0) * D2R;
    var f = [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el)];
    var p0 = aircraftToCart({x: BALL[0], y: BALL[1], z: BALL[2]});
    var p1 = aircraftToCart({x: BALL[0] + 1000 * f[0], y: BALL[1] + 1000 * f[1], z: BALL[2] + 1000 * f[2]});
    var from = geo.Coord.new().set_xyz(p0.x, p0.y, p0.z);
    var to = geo.Coord.new().set_xyz(p1.x, p1.y, p1.z);
    return {from: from, p0: p0, dir: {x: (p1.x - p0.x) / 1000, y: (p1.y - p0.y) / 1000, z: (p1.z - p0.z) / 1000},
            bearing: math.mod(from.course_to(to), 360.0)};
}

# where the line of sight meets the ground, within range metres: {lat, lon, elevation (m), slant (m)}, or nil
var ground_point = func(s, range) {
    var hit = get_cart_ground_intersection(s.p0, s.dir);
    if (hit == nil)
        return nil;
    var c = geo.Coord.new().set_latlon(hit.lat, hit.lon, hit.elevation);
    var slant = s.from.direct_distance_to(c);
    if (slant > range)
        return nil;
    return {lat: hit.lat, lon: hit.lon, elevation: hit.elevation, slant: slant};
}

# ------------------------------------------------------------------------------------------------ building it

var build = func {
    var x = at_left(35);
    var base = func(i) { return at_y(57.5) + i * LINE; };

    # top left: a satellite and the signal's bars, the title, the aircraft
    var icon = path();
    line(icon, at_left(37), at_y(56), at_left(55), at_y(40));
    line(icon, at_left(41), at_y(42), at_left(52), at_y(53));
    forindex (var i; [0, 1, 2, 3])
        line(icon, at_left(62 + 5 * i), at_y(57), at_left(62 + 5 * i), at_y(53 - 4 * i));
    put(text(at_left(100), base(0), "left-baseline"), "FLIR SYSTEMS");
    parts.own_pos = text(x, base(1), "left-baseline");
    parts.own_spd = text(x, base(2), "left-baseline");
    parts.own_alt = text(x, base(3), "left-baseline");
    parts.date = text(x, at_y(229.5), "left-baseline");
    parts.time = text(x, at_y(258.5), "left-baseline");
    parts.north = path();
    parts.north_n = text(at_left(95), at_y(345), "center-center");
    put(parts.north_n, "N");

    # top middle: the compass tape
    parts.bearing = text(at_middle(960), at_y(58), "center-baseline");
    parts.tape = path();
    var cx = at_middle(960);
    path().setColorFill(GREEN).moveTo(cx - 14 * S, at_y(66)).lineTo(cx + 14 * S, at_y(66)).lineTo(cx, at_y(79)).close();
    parts.letters = {};
    foreach (var l; [["N", 0], ["E", 90], ["S", 180], ["W", 270]]) {
        parts.letters[l[0]] = text(at_middle(960), at_y(117), "center-baseline");
        put(parts.letters[l[0]], l[0]);
    }

    # top right: the ground point, the laser's return
    var right = at_right(1880);
    parts.geo_pos = text(right, at_y(87), "right-baseline");
    parts.geo_spd = text(right, at_y(116.5), "right-baseline");
    parts.geo_elv = text(right, at_y(145.5), "right-baseline");
    parts.lrf = [];
    forindex (var i; [0, 1, 2, 3, 4])
        append(parts.lrf, text(right, at_y(229.5 + 29 * i), "right-baseline"));

    # the crosshair
    var cy = at_y(540);
    var r = path();
    line(r, cx - 67 * S, cy, cx - 32 * S, cy);
    line(r, cx + 32 * S, cy, cx + 67 * S, cy);
    line(r, cx, cy - 65 * S, cx, cy - 35 * S);
    line(r, cx, cy + 35 * S, cx, cy + 65 * S);
    line(r, cx - 15 * S, cy - 15 * S, cx + 15 * S, cy + 15 * S);
    line(r, cx - 15 * S, cy + 15 * S, cx + 15 * S, cy - 15 * S);
    line(r, cx - 133 * S, cy - 6 * S, cx - 133 * S, cy + 6 * S);
    line(r, cx + 133 * S, cy - 6 * S, cx + 133 * S, cy + 6 * S);

    # bottom left: the lasers, the sensor, the zoom
    put(text(x, at_y(714), "left-baseline"), "LRF L");
    put(text(x + 6 * CHAR, at_y(714), "left-baseline", RED), "ARMED");
    put(text(x, at_y(742.5), "left-baseline"), "LP  C");
    put(text(x + 6 * CHAR, at_y(742.5), "left-baseline"), "SAFE");
    put(text(x, at_y(885), "left-baseline"), "HDIR");
    parts.polarity = text(x, at_y(914), "left-baseline");
    put(text(x, at_y(942), "left-baseline"), "FOC AUT");
    parts.exposure = text(x, at_y(971), "left-baseline");
    put(text(x, at_y(1027), "left-baseline"), "W");
    put(text(at_left(318), at_y(1027), "left-baseline"), "N");
    var bar = path();
    var y = at_y(1018);
    line(bar, at_left(70), y, at_left(300), y);
    foreach (var f; FIELDS) {                   # a tick at each field of the zoom
        var t = math.ln(FIELDS[0] / f) / math.ln(FIELDS[0] / FIELDS[size(FIELDS) - 1]);
        var bx = at_left(70) + t * (at_left(300) - at_left(70));
        line(bar, bx, y, bx, y - 8 * S);
    }
    parts.zoom = path().setColorFill(GREEN);
    parts.width = text(at_left(462), at_y(1027), "right-baseline");

    # the dials: elevation (an arc from straight up, through level at the right, to straight back) and azimuth (a ring, the nose up)
    parts.el_c = [at_middle(880), at_y(975)];
    parts.az_c = [at_middle(1040), at_y(975)];
    var rad = 48 * S;
    var tick = 10 * S;
    var dial = path();
    var ex = parts.el_c[0];
    var ey = parts.el_c[1];
    for (var a = 90; a >= -180; a -= 5) {
        var px = ex + rad * math.cos(a * D2R);
        var py = ey - rad * math.sin(a * D2R);
        if (a == 90) dial.moveTo(px, py); else dial.lineTo(px, py);
    }
    line(dial, ex, ey - rad, ex, ey - rad - tick);                  # straight up, straight down, straight back: ticks out
    line(dial, ex, ey + rad, ex, ey + rad + tick);
    line(dial, ex - rad, ey, ex - rad - tick, ey);
    line(dial, ex + rad - tick, ey, ex + rad + tick, ey);           # level: across the arc
    var ax = parts.az_c[0];
    var ay = parts.az_c[1];
    for (var a = 0; a <= 360; a += 5) {
        var px = ax + rad * math.sin(a * D2R);
        var py = ay - rad * math.cos(a * D2R);
        if (a == 0) dial.moveTo(px, py); else dial.lineTo(px, py);
    }
    foreach (var a; [0, 90, 180, 270]) {
        var s = math.sin(a * D2R);
        var c = math.cos(a * D2R);
        line(dial, ax + (rad - tick) * s, ay - (rad - tick) * c, ax + (rad + tick) * s, ay - (rad + tick) * c);
    }
    parts.needles = path();
    parts.el_text = text(at_middle(830), at_y(1027), "right-baseline");
    parts.az_text = text(at_middle(1088), at_y(1027), "left-baseline");

    # bottom right: the turret's mode
    parts.mode = text(right, at_y(885), "right-baseline");
}

# ------------------------------------------------------------------------------------------------ keeping it up to date

var shown = nil;
var drawn = nil;                            # the angles the moving lines were drawn for
var ticks = 0;
var SLOW = 4;                               # the texts and the ground point every SLOW ticks (the ground point is a terrain intersection)

var update = func {
    var on = (is_on() and gp(P ~ "symbology", 1)) ? 1 : 0;
    if (on != shown) {                      # (every write to an element makes the Canvas draw again)
        shown = on;
        drawn = nil;
        root.setVisible(on);
    }
    if (!on)
        return;
    var s = sight();
    var az = gp(P ~ "azimuth-deg", 0.0);
    var el = gp(P ~ "elevation-deg", 0.0);
    var fov = gp(P ~ "fov-deg", FIELDS[0]);
    var now = sprintf("%.1f %.1f %.1f %.2f", s.bearing, az, el, fov);
    if (now != drawn) {
        drawn = now;
        lines(s.bearing, az, el, fov);
    }
    ticks += 1;
    if (math.mod(ticks, SLOW) == 1)
        texts(s, az, el, fov);
}

# the lines that move: the north arrow, the compass tape, the zoom's caret, the dials' needles
var lines = func(bearing, az, el, fov) {
    # the north arrow: north's direction in the picture, clockwise from up
    var n = (360.0 - bearing) * D2R;
    var ux = math.sin(n);
    var uy = -math.cos(n);
    var nx = at_left(95);
    var ny = at_y(345);
    var half = 30 * S;
    var gap = 9 * S;
    var head = 8 * S;
    parts.north.reset();
    line(parts.north, nx - ux * half, ny - uy * half, nx - ux * gap, ny - uy * gap);
    line(parts.north, nx + ux * gap, ny + uy * gap, nx + ux * half, ny + uy * half);
    foreach (var side; [-1, 1]) {
        var b = n + math.pi + side * 0.5;
        line(parts.north, nx + ux * half, ny + uy * half, nx + ux * half + head * math.sin(b), ny + uy * half - head * math.cos(b));
    }

    # the compass tape: a tick each 10 degrees, a long one each 30, the cardinal points under them
    var cx = at_middle(960);
    var scale = 1.53 * S;
    var bottom = at_y(92);
    parts.tape.reset();
    for (var mark = 0; mark < 360; mark += 10) {
        var d = wrap180(mark - bearing);
        if (math.abs(d) <= 95) {
            var tx = cx + d * scale;
            line(parts.tape, tx, bottom, tx, math.mod(mark, 30) == 0 ? at_y(78) : at_y(83));
        }
    }
    foreach (var l; [["N", 0], ["E", 90], ["S", 180], ["W", 270]]) {
        var d = wrap180(l[1] - bearing);
        parts.letters[l[0]].setVisible(math.abs(d) <= 95);
        parts.letters[l[0]].setTranslation(cx + d * scale, at_y(117));
    }

    # the zoom: wide at the left, narrow at the right, on a logarithmic scale
    var zoomed = math.clamp(math.ln(FIELDS[0] / fov) / math.ln(FIELDS[0] / FIELDS[size(FIELDS) - 1]), 0.0, 1.0);
    var zx = at_left(70) + zoomed * (at_left(300) - at_left(70));
    parts.zoom.reset().moveTo(zx - 9 * S, at_y(1004)).lineTo(zx + 9 * S, at_y(1004)).lineTo(zx, at_y(1014)).close();

    # the dials
    var rad = 44 * S;
    var ec = parts.el_c;
    var ac = parts.az_c;
    parts.needles.reset();
    line(parts.needles, ec[0], ec[1], ec[0] + rad * math.cos(el * D2R), ec[1] - rad * math.sin(el * D2R));
    line(parts.needles, ac[0], ac[1], ac[0] + rad * math.sin(az * D2R), ac[1] - rad * math.cos(az * D2R));
}

var texts = func(s, az, el, fov) {
    # the aircraft
    put(parts.own_pos, lat_lon(gp("/position/latitude-deg", 0), gp("/position/longitude-deg", 0)));
    put(parts.own_spd, sprintf("SPD %5d KTS  HDG %5d °T", gp("/velocities/groundspeed-kt", 0), math.mod(math.round(gp("/orientation/heading-deg", 0)), 360)));
    put(parts.own_alt, sprintf("ALT %5d FT", gp("/position/altitude-ft", 0)));
    put(parts.date, sprintf("%02d/%02d/%02d", gp("/sim/time/utc/month", 1), gp("/sim/time/utc/day", 1), math.mod(gp("/sim/time/utc/year", 2000), 100)));
    put(parts.time, sprintf("%02d:%02d:%02d Z", gp("/sim/time/utc/hour", 0), gp("/sim/time/utc/minute", 0), gp("/sim/time/utc/second", 0)));
    put(parts.bearing, sprintf("%d°T", math.mod(math.round(s.bearing), 360)));

    # the ground point under the crosshair
    var g = ground_point(s, GEO_RANGE);
    if (g != nil) {
        put(parts.geo_pos, lat_lon(g.lat, g.lon));
        put(parts.geo_elv, sprintf("ELV %5d FT   SLT %5.1f NM", g.elevation * M2FT, g.slant * M2NM));
        put(parts.width, sprintf("%d FT", 2.0 * g.slant * math.tan(fov * D2R / 2) * M2FT));
    } else {
        put(parts.geo_pos, "--.-----° -       ---.-----° -");
        put(parts.geo_elv, "ELV  ---- FT   SLT  --.- NM");
        put(parts.width, "---- FT");
    }
    put(parts.geo_spd, "SPD     0 KTS  HDG   --- °T");

    # the laser's last return
    if (lrf == nil) {
        foreach (var row; parts.lrf)
            put(row, "");
    } else {
        put(parts.lrf[0], "LRF TARGET");
        if (contains(lrf, "none")) {
            put(parts.lrf[1], "NO RETURN");
            foreach (var i; [2, 3, 4])
                put(parts.lrf[i], "");
        } else {
            put(parts.lrf[1], deg_lat(lrf.lat));
            put(parts.lrf[2], deg_lon(lrf.lon));
            put(parts.lrf[3], sprintf("ELV %5d FT", lrf.elevation * M2FT));
            put(parts.lrf[4], sprintf("SLT %5.1f NM", lrf.slant * M2NM));
        }
    }

    # the sensor, the dials' figures, the mode
    var palette = ["", " IRN", " RBW"][math.clamp(gp(P ~ "palette", 0), 0, 2)];
    put(parts.polarity, (gp(P ~ "polarity", 0) ? "H BH" : "H WH") ~ palette);
    put(parts.exposure, gp(P ~ "equalize", 0.7) >= 0.5 ? "EXP HST" : "EXP AUT");
    put(parts.el_text, sprintf("%d°", math.round(el)));
    put(parts.az_text, sprintf("%d°", math.mod(math.round(az), 360)));
    put(parts.mode, mode_name());
}

# ------------------------------------------------------------------------------------------------ the keys

# the arrow keys repeat while held: these act once a press (a call less than PRESS_GAP after the last is the key's repeat)
var PRESS_GAP = 0.6;
var last_press = {};

var first_press = func(name) {
    var now = systime();
    var fresh = now - (contains(last_press, name) ? last_press[name] : 0) > PRESS_GAP;
    last_press[name] = now;
    return fresh;
}

var symbology = func {
    if (first_press("symbology"))
        setprop(P ~ "symbology", gp(P ~ "symbology", 1) ? 0 : 1);
}

# the laser rangefinder: the ground point along the line of sight, if within its range
var fire_laser = func {
    if (!first_press("laser") or !is_on())
        return;
    var g = ground_point(sight(), LRF_RANGE);
    lrf = g == nil ? {none: 1} : g;
}

# ------------------------------------------------------------------------------------------------ start

# the placement finds the screen only once the aircraft's model is loaded: look, and place it again while it has found nothing
var place = func {
    var msg = cv._node.getValue("placement[0]/status-msg");
    if (msg == "Ok") {
        place_timer.stop();
        return;
    }
    if (msg != nil) {
        cv._node.removeChildren("placement");
        cv.addPlacement({"node": "al3-camera-screen", "texture": "emissive"});
    }
}

var make = func {
    cv = canvas.new({"name": "al3-flir-symbology", "size": [SYM_W, SYM_H], "view": [SYM_W, SYM_H], "mipmapping": 1});
    cv.setColorBackground(0, 0, 0, 0);
    cv.addPlacement({"node": "al3-camera-screen", "texture": "emissive"});
    root = cv.createGroup();
    build();
    root.setVisible(0);
    sym_timer = maketimer(SYM_TICK, update);
    sym_timer.start();
    place_timer = maketimer(1.0, place);
    place_timer.start();
}

setlistener("/sim/signals/fdm-initialized", func(n) {
    if (n.getBoolValue() and cv == nil)
        make();
}, 1, 0);
