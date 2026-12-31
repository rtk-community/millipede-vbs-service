#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vbs/vbs_gga.h"

/* A partial field cannot supply a position or a height component. */
static int number(const char *s, double *out) {
	char *end;

	*out = strtod(s, &end);
	return end != s && *end == '\0' && isfinite(*out);
}

/* ddmm.mmmm -> degrees; -1 on a malformed field */
static int dm_to_deg(const char *s, int lon, double *out) {
	double v, deg, min;

	if (!number(s, &v) || v < 0.0)
		return -1;
	deg = floor(v / 100.0);
	min = v - deg * 100.0;
	/* the assembled value, not just the degrees: "9052" is 90 deg 52 min */
	if (min >= 60.0 || deg + min / 60.0 > (lon ? 180.0 : 90.0))
		return -1;
	*out = deg + min / 60.0;
	return 0;
}

int vbs_gga_parse(const char *line, struct vbs_gga *out) {
	const char *dollar, *star;
	char buf[256], *f[20], *p;
	int nf = 0;
	double lat, lon;

	memset(out, 0, sizeof *out);
	if (line == NULL || (dollar = strchr(line, '$')) == NULL)
		return -1;
	/* $GPGGA, $GNGGA, $GLGGA ... : talker varies, sentence is what matters */
	if (strlen(dollar) < 10 || dollar[1] != 'G' || strncmp(dollar + 3, "GGA,", 4) != 0)
		return -1;
	if (snprintf(buf, sizeof buf, "%s", dollar + 1) >= (int)sizeof buf)
		return -1;
	p = buf + strcspn(buf, "\r\n");
	if (p[strspn(p, "\r\n")] != '\0')
		return -1;	/* a line break must not hide a checksum */
	*p = '\0';
	/* checksum, when present: XOR of everything between $ and * */
	if ((star = strchr(buf, '*')) != NULL) {
		unsigned x = 0;

		for (p = buf; p < star; p++)
			x ^= (unsigned char)*p;
		if (strlen(star + 1) != 2 || !isxdigit((unsigned char)star[1]) ||
		    !isxdigit((unsigned char)star[2]) || strtoul(star + 1, NULL, 16) != x)
			return -1;
		buf[star - buf] = '\0';
	}
	for (p = buf; nf < 20 && p != NULL; nf++) {
		f[nf] = p;
		p = strchr(p, ',');
		if (p)
			*p++ = '\0';
	}
	if (nf < 10)
		return -1;
	/* 0 talker+GGA, 1 time, 2 lat, 3 N/S, 4 lon, 5 E/W, 6 quality, 7 nsat, 8 hdop, 9 alt, 10 M,
	 * 11 geoid sep, 12 M, 13 age, 14 station */
	if (dm_to_deg(f[2], 0, &lat) < 0 || dm_to_deg(f[4], 1, &lon) < 0)
		return -1;
	if (f[3][0] == 'S')
		lat = -lat;
	else if (f[3][0] != 'N')
		return -1;
	if (f[5][0] == 'W')
		lon = -lon;
	else if (f[5][0] != 'E')
		return -1;
	out->lat_deg = lat;
	out->lon_deg = lon;
	out->fix_quality = atoi(f[6]);
	out->nsat = atoi(f[7]);
	if (nf > 11) {
		double alt, sep;

		if (number(f[9], &alt) && number(f[11], &sep) && isfinite(alt + sep)) {
			out->h_ellipsoidal = alt + sep;
			out->has_height = 1;
		}
	}
	return 0;
}
