/* SPDX-License-Identifier: AGPL-3.0-only
 * Exercise the daemon's normal housekeeping with an offline RTCM feed. */
#include <assert.h>

#define main vbsd_main
#include "../tools/vbsd.c"
#undef main

static void announce(struct daemon *d, int type, double east, double up, double now) {
	static rtcm_t tx;
	struct vbs_feed_sink sink = {0};

	assert(init_rtcm(&tx));
	tx.staid = 1;
	tx.sta.pos[0] = RE_WGS84 + up;
	tx.sta.pos[1] = east;
	assert(gen_rtcm3(&tx, type, 0, 0));
	vbs_feed_input(d->feeds[0].feed, tx.buff, tx.nbyte, now, &sink);
	free_rtcm(&tx);
	housekeeping(d, now);
}

static int replay(int enabled) {
	static struct daemon d;
	struct vbs_basecache_entry e = {0};
	FILE *log = tmpfile();
	int saved = dup(STDERR_FILENO), changes = 0, returns = 0;
	char line[256];

	assert(log && saved >= 0);
	assert(dup2(fileno(log), STDERR_FILENO) >= 0);
	memset(&d.feeds[0], 0, sizeof d.feeds[0]);
	e.xyz[0] = RE_WGS84;
	d.bc.e = &e;
	d.bc.n = d.nfeeds = d.feeds[0].refs = 1;
	d.connect_grace_s = 30;
	d.watch_reference = enabled;
	assert(vbs_feed_nav_init(&d.nav) == 0);
	d.feeds[0].feed = vbs_feed_open_offline("SIM", &d.nav, 30);
	assert(d.feeds[0].feed);
	announce(&d, 1005, 0, 0, 1);
	announce(&d, 1006, 0, .12, 2);
	announce(&d, 1005, .12, 0, 14); /* eleven missing seconds */
	announce(&d, 1005, .12, 0, 15);
	announce(&d, 1006, .04, 0, 16); /* inside the hysteresis band */
	announce(&d, 1006, .12, 0, 17);
	announce(&d, 1006, 0, 0, 18);
	announce(&d, 1006, .12, 0, 19);
	assert(e.xyz[0] == RE_WGS84 && e.xyz[1] == 0 && e.stream_ok == 0);
	vbs_feed_close(d.feeds[0].feed);
	vbs_feed_nav_free(&d.nav);
	fflush(stderr);
	assert(dup2(saved, STDERR_FILENO) >= 0);
	close(saved);
	rewind(log);
	while (fgets(line, sizeof line, log)) {
		changes += strstr(line, "reference shifted") != NULL;
		returns += strstr(line, "reference restored") != NULL;
	}
	fclose(log);
	printf("watch=%d changes=%d returns=%d\n", enabled, changes, returns);
	return changes == 2*enabled && returns == enabled;
}

int main(void) {
	return replay(0) && replay(1) ? 0 : 1;
}
