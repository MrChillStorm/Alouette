# The radar altimeter's beam.
#
# A radio altimeter does not measure the one point straight below. Its antennas see a wide cone fixed to the airframe,
# and it tracks the nearest surface in it. Over a town it goes on reading the roofs nearby instead of dropping into every
# gap between them, and in a bank its cone tilts with the aircraft. The cone here is 25 degrees to each side (real
# antennas: 20 to 45).
#
# The ground is looked at a few points in each frame (geodinfo), spread over the cone's footprint and a little ahead
# along the track. The points are remembered by their place on the earth, so each stays good while it is in the cone,
# and the nearest one is kept until it leaves. Systems/instrumentation.xml adds the instrument's own short lag.

var HALF_BEAM_DEG = 25.0;
var NEW_PER_FRAME = 4;          # ground points looked at in each frame
var KEEP = 160;                 # ground points remembered
var LEAD_S = 0.4;               # the new points are centred where the footprint will be this much later
var MAX_HEIGHT_FT = 900.0;      # the dial ends at 850 ft: higher up, the point straight below is enough

var J = "/fdm/jsbsim/";
var DEG = math.pi / 180.0;
var FT_PER_DEG = 364567.0;      # one degree of latitude
var COS_HALF = math.cos(HALF_BEAM_DEG * DEG);
var TAN_HALF = math.sin(HALF_BEAM_DEG * DEG) / COS_HALF;

var points = [];                # [latitude, longitude, elevation ft]
var next = 0;                   # where the next point goes
var nearest = -1;               # the point the instrument is tracking
var count = 0;

var fraction = func(x) { return x - int(x); }

var invalid = func {
    points = [];
    next = 0;
    nearest = -1;
    setprop(J ~ "instruments/radalt-beam-valid", 0);
}

var update = func {
    var below = getprop(J ~ "position/h-agl-ft");           # straight below the centre of gravity
    var phi = getprop(J ~ "attitude/phi-rad");
    if (below == nil or phi == nil) return;
    if (below > MAX_HEIGHT_FT) return invalid();
    var theta = getprop(J ~ "attitude/theta-rad");
    var psi = getprop(J ~ "attitude/psi-rad");
    var alt = getprop(J ~ "position/geod-alt-ft");
    var lat = getprop(J ~ "position/lat-geod-deg");
    var lon = getprop(J ~ "position/long-gc-deg");
    var ft_lon = FT_PER_DEG * math.cos(lat * DEG);

    # the beam's axis, the aircraft's own "down", as north, east and down
    var bn = math.cos(psi) * math.sin(theta) * math.cos(phi) + math.sin(psi) * math.sin(phi);
    var be = math.sin(psi) * math.sin(theta) * math.cos(phi) - math.cos(psi) * math.sin(phi);
    var bd = math.cos(theta) * math.cos(phi);

    # new points, spread evenly over where the cone meets level ground
    var height = below > 3.0 ? below : 3.0;
    var steep = bd > 0.5 ? bd : 0.5;
    var centre_n = height * bn / steep + LEAD_S * getprop(J ~ "velocities/v-north-fps");
    var centre_e = height * be / steep + LEAD_S * getprop(J ~ "velocities/v-east-fps");
    var spread = 1.1 * height * TAN_HALF;
    for (var k = 0; k < NEW_PER_FRAME; k += 1) {
        count = math.mod(count + 1, 100000);
        var r = spread * math.sqrt(fraction(count * 0.7548776662));
        var a = 2.0 * math.pi * fraction(count * 0.5698402910);
        var p_lat = lat + (centre_n + r * math.cos(a)) / FT_PER_DEG;
        var p_lon = lon + (centre_e + r * math.sin(a)) / ft_lon;
        var g = geodinfo(p_lat, p_lon, alt * 0.3048);       # the highest surface there below the aircraft
        if (g == nil) continue;
        var point = [p_lat, p_lon, g[0] / 0.3048];
        if (size(points) < KEEP) {
            append(points, point);
            continue;
        }
        if (next == nearest) next = math.mod(next + 1, KEEP);
        points[next] = point;
        next = math.mod(next + 1, KEEP);
    }

    # the nearest surface in the cone; the point straight below counts when the cone covers it
    var best = bd >= COS_HALF ? below : nil;
    nearest = -1;
    var i = 0;
    foreach (var p; points) {
        var dn = (p[0] - lat) * FT_PER_DEG;
        var de = (p[1] - lon) * ft_lon;
        var dd = alt - p[2];
        if (dd > 0.0 and (best == nil or dd < best)) {
            var distance = math.sqrt(dn * dn + de * de + dd * dd);
            if ((best == nil or distance < best) and dn * bn + de * be + dd * bd >= COS_HALF * distance) {
                best = distance;
                nearest = i;
            }
        }
        i += 1;
    }
    if (best == nil) best = below;      # nothing in the cone (a steep bank before the points are there)

    setprop(J ~ "instruments/radalt-beam-ft", best - (getprop(J ~ "instruments/agl-offset-ref") or 0.0));
    setprop(J ~ "instruments/radalt-beam-valid", 1);
}

var timer = maketimer(0.0, update);     # once in every frame
timer.start();
