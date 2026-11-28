/*
 * ws03-onvif: minimal open (no-auth) ONVIF + WS-Discovery responder for the Yoton WS03.
 * Pure C, no external libs.
 *
 *   ws03-onvif [-I ifname] [-p http_port] [-d disc_port] [-c ctrl_port] [-m motor_path] [-U]
 *     defaults: -I wlan0 -p 8000 -d 3702 -c 8091 -m /usr/bin/ws03-motor ; -U disables UDP discovery.
 *
 * Imaging/IrCutFilter go to the ak_rtsp control socket (127.0.0.1:ctrl_port);
 * PTZ goes to `ws03-motor` (fork/execv, no shell). Everything is UNTESTED on the camera.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define MAIN_W 2304
#define MAIN_H 1296
#define SUB_W 640
#define SUB_H 360
#define MAXCHILD 8

static char g_if[IFNAMSIZ] = "wlan0";
static char g_motor[128] = "/usr/bin/ws03-motor";
static int g_http = 8000, g_disc = 3702, g_ctl = 8091, g_udp = 1;
static int g_nchild;

/* ---------------------------------------------------------------- output */
static char ob[20480];
static size_t on;
static int g_fault;

static void ap(const char *f, ...) __attribute__((format(printf, 1, 2)));
static void ap(const char *f, ...)
{
	va_list a;
	int r;
	if (on >= sizeof(ob) - 1)
		return;
	va_start(a, f);
	r = vsnprintf(ob + on, sizeof(ob) - on, f, a);
	va_end(a);
	if (r > 0) {
		on += (size_t)r;
		if (on >= sizeof(ob))
			on = sizeof(ob) - 1;
	}
}

#define ENV_OPEN \
	"<?xml version=\"1.0\" encoding=\"UTF-8\"?>" \
	"<env:Envelope xmlns:env=\"http://www.w3.org/2003/05/soap-envelope\"" \
	" xmlns:tds=\"http://www.onvif.org/ver10/device/wsdl\"" \
	" xmlns:trt=\"http://www.onvif.org/ver10/media/wsdl\"" \
	" xmlns:tptz=\"http://www.onvif.org/ver20/ptz/wsdl\"" \
	" xmlns:timg=\"http://www.onvif.org/ver20/imaging/wsdl\"" \
	" xmlns:tt=\"http://www.onvif.org/ver10/schema\"" \
	" xmlns:ter=\"http://www.onvif.org/ver10/error\"><env:Body>"

static void env_begin(void)
{
	on = 0;
	g_fault = 0;
	ap(ENV_OPEN);
}

static void fault(const char *sub, const char *msg)
{
	env_begin();
	g_fault = 1;
	ap("<env:Fault><env:Code><env:Value>env:Sender</env:Value><env:Subcode>"
	   "<env:Value>%s</env:Value></env:Subcode></env:Code><env:Reason>"
	   "<env:Text xml:lang=\"en\">%s</env:Text></env:Reason></env:Fault>", sub, msg);
}

/* ------------------------------------------------------------ XML helpers */
/* Find start tag with local name `name` at/after `from`. Returns pointer just
 * past the tag name (attributes follow), or NULL. */
static const char *find_el(const char *from, const char *name)
{
	size_t nl = strlen(name);
	const char *p = from;
	while (p && (p = strchr(p, '<')) != NULL) {
		const char *t = ++p, *e, *loc;
		if (*t == '/' || *t == '?' || *t == '!')
			continue;
		e = t;
		while (*e && *e != ' ' && *e != '>' && *e != '/' && *e != '\t' && *e != '\r' && *e != '\n')
			e++;
		loc = t;
		for (const char *q = t; q < e; q++)
			if (*q == ':')
				loc = q + 1;
		if ((size_t)(e - loc) == nl && !strncmp(loc, name, nl))
			return e;
	}
	return NULL;
}

static int el_text(const char *from, const char *name, char *out, size_t n)
{
	const char *a = find_el(from, name), *s, *e;
	size_t l;
	if (!a || !(s = strchr(a, '>')) || s[-1] == '/')
		return 0;
	s++;
	e = strchr(s, '<');
	if (!e)
		return 0;
	l = (size_t)(e - s);
	if (l >= n)
		return 0;
	memcpy(out, s, l);
	out[l] = 0;
	return 1;
}

static int el_attr(const char *from, const char *name, const char *attr, char *out, size_t n)
{
	const char *a = find_el(from, name), *end, *p;
	size_t al = strlen(attr);
	if (!a || !(end = strchr(a, '>')))
		return 0;
	for (p = a; p < end; p++) {
		if ((*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') && !strncmp(p + 1, attr, al) &&
		    p[1 + al] == '=') {
			char q = p[2 + al];
			const char *v = p + 3 + al, *ve;
			size_t l;
			if (q != '"' && q != '\'')
				return 0;
			ve = memchr(v, q, (size_t)(end - v));
			if (!ve)
				return 0;
			l = (size_t)(ve - v);
			if (l >= n)
				return 0;
			memcpy(out, v, l);
			out[l] = 0;
			return 1;
		}
	}
	return 0;
}

/* name of first element inside <..:Body> */
static int find_op(const char *b, char *name, size_t n)
{
	const char *p = b;
	while ((p = strstr(p, "Body")) != NULL) {
		const char *q = p - 1;
		if (p > b && *q == ':')
			while (q > b && *q != '<' && !isspace((unsigned char)*q))
				q--;
		if (p > b && *q == '<' && q[1] != '/' && (p[4] == '>' || p[4] == ' ')) {
			const char *s = strchr(p, '>'), *e;
			size_t l;
			if (!s)
				return 0;
			/* next start tag after Body */
			s = strchr(p, '>');
			while (s && (s = strchr(s, '<')) != NULL) {
				if (s[1] != '/' && s[1] != '?' && s[1] != '!')
					break;
				s++;
			}
			if (!s)
				return 0;
			s++;
			e = s;
			while (*e && *e != ' ' && *e != '>' && *e != '/' && *e != '\t' && *e != '\r' && *e != '\n')
				e++;
			for (const char *t = s; t < e; t++)
				if (*t == ':')
					s = t + 1;
			l = (size_t)(e - s);
			if (!l || l >= n)
				return 0;
			memcpy(name, s, l);
			name[l] = 0;
			return 1;
		}
		p += 4;
	}
	return 0;
}

/* ------------------------------------------------------------ system bits */
static int ifreq_get(unsigned long req, struct ifreq *ifr)
{
	int s = socket(AF_INET, SOCK_DGRAM, 0), r;
	if (s < 0)
		return -1;
	memset(ifr, 0, sizeof(*ifr));
	snprintf(ifr->ifr_name, IFNAMSIZ, "%s", g_if);
	r = ioctl(s, req, ifr);
	close(s);
	return r;
}

static in_addr_t if_ip(void)
{
	struct ifreq ifr;
	if (ifreq_get(SIOCGIFADDR, &ifr) < 0)
		return 0;
	return ((struct sockaddr_in *)&ifr.ifr_addr)->sin_addr.s_addr;
}

static void if_mac(unsigned char m[6])
{
	struct ifreq ifr;
	memset(m, 0, 6);
	if (ifreq_get(SIOCGIFHWADDR, &ifr) == 0)
		memcpy(m, ifr.ifr_hwaddr.sa_data, 6);
}

static void dev_uuid(char *out, size_t n)
{
	unsigned char m[6];
	if_mac(m);
	snprintf(out, n, "urn:uuid:5f1a0000-5303-4000-8000-%02x%02x%02x%02x%02x%02x", m[0], m[1], m[2], m[3],
		 m[4], m[5]);
}

/* -------------------------------------------------------- subprocess/ctl */
static int run(char *const argv[], char *out, size_t n)
{
	int pf[2], st = 0, fd;
	pid_t pid;
	size_t len = 0;
	long deadline = time(NULL) + 6;
	if (out && n)
		out[0] = 0;
	if (pipe(pf) < 0)
		return -1;
	pid = fork();
	if (pid < 0) {
		close(pf[0]);
		close(pf[1]);
		return -1;
	}
	if (pid == 0) {
		dup2(pf[1], 1);
		fd = open("/dev/null", O_RDWR);
		if (fd >= 0) {
			dup2(fd, 0);
			dup2(fd, 2);
		}
		for (fd = 3; fd < 64; fd++)
			close(fd);
		execv(argv[0], argv);
		_exit(127);
	}
	close(pf[1]);
	for (;;) {
		struct pollfd p = { pf[0], POLLIN, 0 };
		long left = (deadline - time(NULL)) * 1000;
		ssize_t r;
		if (left <= 0) {
			kill(pid, SIGKILL);
			break;
		}
		if (poll(&p, 1, (int)left) <= 0)
			continue;
		if (out && len + 1 < n)
			r = read(pf[0], out + len, n - 1 - len);
		else {
			char tmp[256];
			r = read(pf[0], tmp, sizeof(tmp));
		}
		if (r <= 0)
			break;
		if (out && len + 1 < n)
			len += (size_t)r;
	}
	if (out && n)
		out[len < n ? len : n - 1] = 0;
	close(pf[0]);
	waitpid(pid, &st, 0);
	return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
}

static int motor(char *out, size_t n, const char *a1, const char *a2, const char *a3, const char *a4,
		 const char *a5, const char *a6, const char *a7)
{
	char *av[10];
	const char *a[7] = { a1, a2, a3, a4, a5, a6, a7 };
	int k = 0;
	av[k++] = g_motor;
	for (int i = 0; i < 7; i++)
		if (a[i])
			av[k++] = (char *)a[i];
	av[k] = NULL;
	return run(av, out, n);
}

/* talk to ak_rtsp control socket; resp = non-LOG lines (LIST: up to '.') */
static int ctl(const char *line, int is_list, char *resp, size_t n)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0), rc = -1;
	struct sockaddr_in sa;
	size_t len = 0;
	long end = time(NULL) + 3;
	char buf[4096];
	size_t bl = 0;
	if (fd < 0)
		return -1;
	if (n)
		resp[0] = 0;
	memset(&sa, 0, sizeof(sa));
	sa.sin_family = AF_INET;
	sa.sin_port = htons((unsigned short)g_ctl);
	sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
	if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
		struct pollfd p = { fd, POLLOUT, 0 };
		int e = 0;
		socklen_t el = sizeof(e);
		if (errno != EINPROGRESS || poll(&p, 1, 2000) <= 0 ||
		    getsockopt(fd, SOL_SOCKET, SO_ERROR, &e, &el) < 0 || e)
			goto out;
	}
	{
		char cmd[160];
		int cl = snprintf(cmd, sizeof(cmd), "%s\n", line);
		if (cl <= 0 || cl >= (int)sizeof(cmd) || send(fd, cmd, (size_t)cl, MSG_NOSIGNAL) != cl)
			goto out;
	}
	while (time(NULL) <= end) {
		struct pollfd p = { fd, POLLIN, 0 };
		char *nl;
		ssize_t r;
		if (poll(&p, 1, 500) <= 0)
			continue;
		r = recv(fd, buf + bl, sizeof(buf) - 1 - bl, 0);
		if (r <= 0)
			break;
		bl += (size_t)r;
		while ((nl = memchr(buf, '\n', bl)) != NULL) {
			size_t l = (size_t)(nl - buf);
			buf[l] = 0;
			if (l && buf[l - 1] == '\r')
				buf[l - 1] = 0;
			if (strncmp(buf, "LOG ", 4) != 0) {
				if (is_list && !strcmp(buf, ".")) {
					rc = 0;
					goto out;
				}
				if (len + strlen(buf) + 2 < n) {
					memcpy(resp + len, buf, strlen(buf));
					len += strlen(buf);
					resp[len++] = '\n';
					resp[len] = 0;
				}
				if (!is_list) {
					rc = strncmp(buf, "ERR", 3) ? 0 : -1;
					goto out;
				}
			}
			bl -= l + 1;
			memmove(buf, nl + 1, bl);
		}
		if (bl >= sizeof(buf) - 1)
			bl = 0;
	}
out:
	close(fd);
	return rc;
}

static int kv(const char *list, const char *key, char *out, size_t n)
{
	size_t kl = strlen(key);
	const char *p = list;
	while (p && *p) {
		if (!strncmp(p, key, kl) && p[kl] == '=') {
			const char *v = p + kl + 1, *e = strchr(v, '\n');
			size_t l = e ? (size_t)(e - v) : strlen(v);
			if (l >= n)
				return 0;
			memcpy(out, v, l);
			out[l] = 0;
			return 1;
		}
		p = strchr(p, '\n');
		if (p)
			p++;
	}
	return 0;
}

static int ctl_set(const char *key, const char *val)
{
	char line[96], r[128];
	snprintf(line, sizeof(line), "SET %s %s", key, val);
	return ctl(line, 0, r, sizeof(r));
}

static double jnum(const char *j, const char *key, int *ok)
{
	char pat[40];
	const char *p;
	snprintf(pat, sizeof(pat), "\"%s\":", key);
	p = strstr(j, pat);
	if (!p) {
		*ok = 0;
		return 0;
	}
	return strtod(p + strlen(pat), NULL);
}

/* --------------------------------------------------------------- handlers */
struct req {
	const char *body;
	const char *path;
	const char *host; /* local IP the client connected to */
};

#define PTZ_SPACES \
	"<tt:URI>http://www.onvif.org/ver10/tptz/PanTiltSpaces/%s</tt:URI>" \
	"<tt:XRange><tt:Min>-1</tt:Min><tt:Max>1</tt:Max></tt:XRange>" \
	"<tt:YRange><tt:Min>-1</tt:Min><tt:Max>1</tt:Max></tt:YRange>"

static void utc_now(char *o, size_t n)
{
	time_t t = time(NULL);
	struct tm *g = gmtime(&t);
	strftime(o, n, "%Y-%m-%dT%H:%M:%SZ", g);
}

static void op_datetime(const struct req *r)
{
	time_t t = time(NULL);
	struct tm *g = gmtime(&t);
	(void)r;
	ap("<tds:GetSystemDateAndTimeResponse><tds:SystemDateAndTime><tt:DateTimeType>NTP</tt:DateTimeType>"
	   "<tt:DaylightSavings>false</tt:DaylightSavings><tt:TimeZone><tt:TZ>UTC0</tt:TZ></tt:TimeZone>"
	   "<tt:UTCDateTime><tt:Time><tt:Hour>%d</tt:Hour><tt:Minute>%d</tt:Minute><tt:Second>%d</tt:Second></tt:Time>"
	   "<tt:Date><tt:Year>%d</tt:Year><tt:Month>%d</tt:Month><tt:Day>%d</tt:Day></tt:Date></tt:UTCDateTime>"
	   "</tds:SystemDateAndTime></tds:GetSystemDateAndTimeResponse>",
	   g->tm_hour, g->tm_min, g->tm_sec, g->tm_year + 1900, g->tm_mon + 1, g->tm_mday);
}

static void op_caps(const struct req *r)
{
	ap("<tds:GetCapabilitiesResponse><tds:Capabilities>"
	   "<tt:Device><tt:XAddr>http://%s:%d/onvif/device_service</tt:XAddr>"
	   "<tt:System><tt:DiscoveryResolve>false</tt:DiscoveryResolve><tt:DiscoveryBye>false</tt:DiscoveryBye>"
	   "<tt:RemoteDiscovery>false</tt:RemoteDiscovery><tt:SystemBackup>false</tt:SystemBackup>"
	   "<tt:SystemLogging>false</tt:SystemLogging><tt:FirmwareUpgrade>false</tt:FirmwareUpgrade>"
	   "<tt:SupportedVersions><tt:Major>2</tt:Major><tt:Minor>0</tt:Minor></tt:SupportedVersions></tt:System>"
	   "</tt:Device>"
	   "<tt:Imaging><tt:XAddr>http://%s:%d/onvif/imaging_service</tt:XAddr></tt:Imaging>"
	   "<tt:Media><tt:XAddr>http://%s:%d/onvif/media_service</tt:XAddr><tt:StreamingCapabilities>"
	   "<tt:RTPMulticast>false</tt:RTPMulticast><tt:RTP_TCP>true</tt:RTP_TCP><tt:RTP_RTSP_TCP>true</tt:RTP_RTSP_TCP>"
	   "</tt:StreamingCapabilities></tt:Media>"
	   "<tt:PTZ><tt:XAddr>http://%s:%d/onvif/ptz_service</tt:XAddr></tt:PTZ>"
	   "</tds:Capabilities></tds:GetCapabilitiesResponse>",
	   r->host, g_http, r->host, g_http, r->host, g_http, r->host, g_http);
}

static void op_services(const struct req *r)
{
	static const char *ns[4][2] = {
		{ "http://www.onvif.org/ver10/device/wsdl", "device_service" },
		{ "http://www.onvif.org/ver10/media/wsdl", "media_service" },
		{ "http://www.onvif.org/ver20/ptz/wsdl", "ptz_service" },
		{ "http://www.onvif.org/ver20/imaging/wsdl", "imaging_service" },
	};
	ap("<tds:GetServicesResponse>");
	for (int i = 0; i < 4; i++)
		ap("<tds:Service><tds:Namespace>%s</tds:Namespace><tds:XAddr>http://%s:%d/onvif/%s</tds:XAddr>"
		   "<tds:Version><tt:Major>2</tt:Major><tt:Minor>0</tt:Minor></tds:Version></tds:Service>",
		   ns[i][0], r->host, g_http, ns[i][1]);
	ap("</tds:GetServicesResponse>");
}

static void op_svccaps(const struct req *r)
{
	if (strstr(r->path, "media"))
		ap("<trt:GetServiceCapabilitiesResponse><trt:Capabilities><trt:ProfileCapabilities MaximumNumberOfProfiles=\"2\"/>"
		   "<trt:StreamingCapabilities RTPMulticast=\"false\" RTP_TCP=\"true\" RTP_RTSP_TCP=\"true\"/></trt:Capabilities>"
		   "</trt:GetServiceCapabilitiesResponse>");
	else if (strstr(r->path, "ptz"))
		ap("<tptz:GetServiceCapabilitiesResponse><tptz:Capabilities/></tptz:GetServiceCapabilitiesResponse>");
	else if (strstr(r->path, "imaging"))
		ap("<timg:GetServiceCapabilitiesResponse><timg:Capabilities ImageStabilization=\"false\"/>"
		   "</timg:GetServiceCapabilitiesResponse>");
	else
		ap("<tds:GetServiceCapabilitiesResponse><tds:Capabilities/></tds:GetServiceCapabilitiesResponse>");
}

static void op_devinfo(const struct req *r)
{
	unsigned char m[6];
	(void)r;
	if_mac(m);
	ap("<tds:GetDeviceInformationResponse><tds:Manufacturer>Yoton</tds:Manufacturer><tds:Model>WS03</tds:Model>"
	   "<tds:FirmwareVersion>OpenIPC-ws03 1.0</tds:FirmwareVersion>"
	   "<tds:SerialNumber>WS03-%02X%02X%02X%02X%02X%02X</tds:SerialNumber><tds:HardwareId>AK3918AV130</tds:HardwareId>"
	   "</tds:GetDeviceInformationResponse>",
	   m[0], m[1], m[2], m[3], m[4], m[5]);
}

static void op_scopes(const struct req *r)
{
	static const char *s[] = { "onvif://www.onvif.org/type/video_encoder", "onvif://www.onvif.org/type/ptz",
				   "onvif://www.onvif.org/Profile/Streaming", "onvif://www.onvif.org/name/WS03",
				   "onvif://www.onvif.org/hardware/AK3918AV130", "onvif://www.onvif.org/location/unknown" };
	(void)r;
	ap("<tds:GetScopesResponse>");
	for (unsigned i = 0; i < sizeof(s) / sizeof(s[0]); i++)
		ap("<tds:Scopes><tt:ScopeDef>Fixed</tt:ScopeDef><tt:ScopeItem>%s</tt:ScopeItem></tds:Scopes>", s[i]);
	ap("</tds:GetScopesResponse>");
}

static void op_netif(const struct req *r)
{
	unsigned char m[6];
	if_mac(m);
	ap("<tds:GetNetworkInterfacesResponse><tds:NetworkInterfaces token=\"%s\"><tt:Enabled>true</tt:Enabled>"
	   "<tt:Info><tt:Name>%s</tt:Name><tt:HwAddress>%02x:%02x:%02x:%02x:%02x:%02x</tt:HwAddress><tt:MTU>1500</tt:MTU></tt:Info>"
	   "<tt:IPv4><tt:Enabled>true</tt:Enabled><tt:Config><tt:FromDHCP><tt:Address>%s</tt:Address>"
	   "<tt:PrefixLength>24</tt:PrefixLength></tt:FromDHCP></tt:Config></tt:IPv4>"
	   "</tds:NetworkInterfaces></tds:GetNetworkInterfacesResponse>",
	   g_if, g_if, m[0], m[1], m[2], m[3], m[4], m[5], r->host);
}

static void op_vsources(const struct req *r)
{
	(void)r;
	ap("<trt:GetVideoSourcesResponse><trt:VideoSources token=\"vsrc0\"><tt:Framerate>15</tt:Framerate>"
	   "<tt:Resolution><tt:Width>%d</tt:Width><tt:Height>%d</tt:Height></tt:Resolution></trt:VideoSources>"
	   "</trt:GetVideoSourcesResponse>", MAIN_W, MAIN_H);
}

static void profile_xml(const char *tag, const char *tok, int w, int h, int br)
{
	ap("<%s token=\"%s\" fixed=\"true\"><tt:Name>%s</tt:Name>"
	   "<tt:VideoSourceConfiguration token=\"vsc0\"><tt:Name>vsc0</tt:Name><tt:UseCount>2</tt:UseCount>"
	   "<tt:SourceToken>vsrc0</tt:SourceToken><tt:Bounds x=\"0\" y=\"0\" width=\"%d\" height=\"%d\"/>"
	   "</tt:VideoSourceConfiguration>"
	   "<tt:VideoEncoderConfiguration token=\"venc_%s\"><tt:Name>venc_%s</tt:Name><tt:UseCount>1</tt:UseCount>"
	   "<tt:Encoding>H264</tt:Encoding><tt:Resolution><tt:Width>%d</tt:Width><tt:Height>%d</tt:Height></tt:Resolution>"
	   "<tt:Quality>5</tt:Quality><tt:RateControl><tt:FrameRateLimit>15</tt:FrameRateLimit>"
	   "<tt:EncodingInterval>1</tt:EncodingInterval><tt:BitrateLimit>%d</tt:BitrateLimit></tt:RateControl>"
	   "<tt:H264><tt:GovLength>30</tt:GovLength><tt:H264Profile>Main</tt:H264Profile></tt:H264>"
	   "<tt:Multicast><tt:Address><tt:Type>IPv4</tt:Type><tt:IPv4Address>0.0.0.0</tt:IPv4Address></tt:Address>"
	   "<tt:Port>0</tt:Port><tt:TTL>0</tt:TTL><tt:AutoStart>false</tt:AutoStart></tt:Multicast>"
	   "<tt:SessionTimeout>PT60S</tt:SessionTimeout></tt:VideoEncoderConfiguration>"
	   "<tt:PTZConfiguration token=\"ptzc0\"><tt:Name>ptzc0</tt:Name><tt:UseCount>2</tt:UseCount>"
	   "<tt:NodeToken>ptznode0</tt:NodeToken></tt:PTZConfiguration></%s>",
	   tag, tok, tok, w, h, tok, tok, w, h, br, tag);
}

static void op_profiles(const struct req *r)
{
	(void)r;
	ap("<trt:GetProfilesResponse>");
	profile_xml("trt:Profiles", "main", MAIN_W, MAIN_H, 2048);
	profile_xml("trt:Profiles", "sub", SUB_W, SUB_H, 512);
	ap("</trt:GetProfilesResponse>");
}

static int prof_token(const struct req *r, const char **tok)
{
	char t[32];
	if (!el_text(r->body, "ProfileToken", t, sizeof(t))) {
		*tok = "main";
		return 1; /* tolerate absent token */
	}
	if (!strcmp(t, "main") || !strcmp(t, "sub")) {
		*tok = t[0] == 'm' ? "main" : "sub";
		return 1;
	}
	fault("ter:InvalidArgVal", "unknown ProfileToken");
	return 0;
}

static void op_profile(const struct req *r)
{
	const char *tok;
	if (!prof_token(r, &tok))
		return;
	ap("<trt:GetProfileResponse>");
	if (tok[0] == 'm')
		profile_xml("trt:Profile", "main", MAIN_W, MAIN_H, 2048);
	else
		profile_xml("trt:Profile", "sub", SUB_W, SUB_H, 512);
	ap("</trt:GetProfileResponse>");
}

static void op_streamuri(const struct req *r)
{
	const char *tok;
	if (!prof_token(r, &tok))
		return;
	ap("<trt:GetStreamUriResponse><trt:MediaUri><tt:Uri>rtsp://%s:554/%s</tt:Uri>"
	   "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
	   "<tt:Timeout>PT0S</tt:Timeout></trt:MediaUri></trt:GetStreamUriResponse>",
	   r->host, tok[0] == 'm' ? "main" : "sub");
}

static void op_snapuri(const struct req *r)
{
	const char *tok;
	if (!prof_token(r, &tok))
		return;
	ap("<trt:GetSnapshotUriResponse><trt:MediaUri><tt:Uri>http://%s/cgi-bin/ws03/snap.cgi</tt:Uri>"
	   "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
	   "<tt:Timeout>PT0S</tt:Timeout></trt:MediaUri></trt:GetSnapshotUriResponse>", r->host);
}

/* ---- PTZ */
static void node_xml(const char *tag)
{
	ap("<%s token=\"ptznode0\" FixedHomePosition=\"true\"><tt:Name>ws03-ptz</tt:Name><tt:SupportedPTZSpaces>"
	   "<tt:AbsolutePanTiltPositionSpace>", tag);
	ap(PTZ_SPACES, "PositionGenericSpace");
	ap("</tt:AbsolutePanTiltPositionSpace><tt:RelativePanTiltTranslationSpace>");
	ap(PTZ_SPACES, "TranslationGenericSpace");
	ap("</tt:RelativePanTiltTranslationSpace><tt:ContinuousPanTiltVelocitySpace>");
	ap(PTZ_SPACES, "VelocityGenericSpace");
	ap("</tt:ContinuousPanTiltVelocitySpace></tt:SupportedPTZSpaces><tt:MaximumNumberOfPresets>8</tt:MaximumNumberOfPresets>"
	   "<tt:HomeSupported>true</tt:HomeSupported></%s>", tag);
}

static void op_nodes(const struct req *r)
{
	(void)r;
	ap("<tptz:GetNodesResponse>");
	node_xml("tptz:PTZNode");
	ap("</tptz:GetNodesResponse>");
}

static void op_node(const struct req *r)
{
	(void)r;
	ap("<tptz:GetNodeResponse>");
	node_xml("tptz:PTZNode");
	ap("</tptz:GetNodeResponse>");
}

static int motor_status(double *pan, double *tilt, double *mp, double *mt, int *moving)
{
	char j[512];
	int ok = 1;
	if (motor(j, sizeof(j), "status", 0, 0, 0, 0, 0, 0) != 0)
		return 0;
	*pan = jnum(j, "pan", &ok);
	*tilt = jnum(j, "tilt", &ok);
	*mp = jnum(j, "max_pan", &ok);
	*mt = jnum(j, "max_tilt", &ok);
	*moving = strstr(j, "\"moving\":true") != NULL || strstr(j, "\"moving\":1") != NULL;
	return ok && *mp > 0 && *mt > 0;
}

static void op_status(const struct req *r)
{
	double p, t, mp, mt;
	int mv;
	char ts[32];
	(void)r;
	if (!motor_status(&p, &t, &mp, &mt, &mv)) {
		fault("ter:Action", "ws03-motor status unavailable");
		return;
	}
	utc_now(ts, sizeof(ts));
	ap("<tptz:GetStatusResponse><tptz:PTZStatus><tt:Position><tt:PanTilt x=\"%.3f\" y=\"%.3f\" "
	   "space=\"http://www.onvif.org/ver10/tptz/PanTiltSpaces/PositionGenericSpace\"/></tt:Position>"
	   "<tt:MoveStatus><tt:PanTilt>%s</tt:PanTilt></tt:MoveStatus><tt:UtcTime>%s</tt:UtcTime>"
	   "</tptz:PTZStatus></tptz:GetStatusResponse>",
	   p / mp * 2 - 1, t / mt * 2 - 1, mv ? "MOVING" : "IDLE", ts);
}

static int get_xy(const char *body, const char *parent, double *x, double *y)
{
	const char *a = find_el(body, parent);
	char sx[24], sy[24];
	if (!a || !el_attr(a, "PanTilt", "x", sx, sizeof(sx)) || !el_attr(a, "PanTilt", "y", sy, sizeof(sy)))
		return 0;
	*x = strtod(sx, NULL);
	*y = strtod(sy, NULL);
	return 1;
}

static int rnd(double v)
{
	return (int)(v + (v < 0 ? -0.5 : 0.5));
}

static int dir(double v)
{
	return v > 0.1 ? 1 : v < -0.1 ? -1 : 0;
}

static void op_cmove(const struct req *r)
{
	double x, y;
	char sx[8], sy[8], st[16] = "", ts[16];
	int secs = 10, rc;
	if (!get_xy(r->body, "Velocity", &x, &y)) {
		fault("ter:InvalidArgVal", "Velocity/PanTilt required");
		return;
	}
	if (el_text(r->body, "Timeout", ts, sizeof(ts)) && !strncmp(ts, "PT", 2)) {
		int v = atoi(ts + 2);
		if (v >= 1 && v <= 60 && strchr(ts, 'S'))
			secs = v;
	}
	if (!dir(x) && !dir(y)) {
		rc = motor(NULL, 0, "stop", 0, 0, 0, 0, 0, 0);
	} else {
		snprintf(sx, sizeof(sx), "%d", dir(x));
		snprintf(sy, sizeof(sy), "%d", dir(y));
		snprintf(st, sizeof(st), "%d", secs * 1000);
		rc = motor(NULL, 0, "cont", "-x", sx, "-y", sy, "-t", st);
	}
	if (rc != 0) {
		fault("ter:Action", "ws03-motor failed");
		return;
	}
	ap("<tptz:ContinuousMoveResponse/>");
}

static void op_rmove(const struct req *r)
{
	double x, y, p, t, mp, mt;
	int mv;
	char sx[16], sy[16];
	if (!get_xy(r->body, "Translation", &x, &y)) {
		fault("ter:InvalidArgVal", "Translation/PanTilt required");
		return;
	}
	if (!motor_status(&p, &t, &mp, &mt, &mv)) {
		fault("ter:Action", "ws03-motor status unavailable");
		return;
	}
	snprintf(sx, sizeof(sx), "%d", rnd(x * mp / 2));
	snprintf(sy, sizeof(sy), "%d", rnd(y * mt / 2));
	if (motor(NULL, 0, "move", "-x", sx, "-y", sy, 0, 0) != 0) {
		fault("ter:Action", "ws03-motor failed");
		return;
	}
	ap("<tptz:RelativeMoveResponse/>");
}

static void op_amove(const struct req *r)
{
	double x, y, p, t, mp, mt;
	int mv;
	char sx[16], sy[16];
	if (!get_xy(r->body, "Position", &x, &y)) {
		fault("ter:InvalidArgVal", "Position/PanTilt required");
		return;
	}
	if (!motor_status(&p, &t, &mp, &mt, &mv)) {
		fault("ter:Action", "ws03-motor status unavailable");
		return;
	}
	if (x < -1) x = -1;
	if (x > 1) x = 1;
	if (y < -1) y = -1;
	if (y > 1) y = 1;
	snprintf(sx, sizeof(sx), "%d", rnd((x + 1) / 2 * mp));
	snprintf(sy, sizeof(sy), "%d", rnd((y + 1) / 2 * mt));
	if (motor(NULL, 0, "goto", "-x", sx, "-y", sy, 0, 0) != 0) {
		fault("ter:Action", "ws03-motor failed");
		return;
	}
	ap("<tptz:AbsoluteMoveResponse/>");
}

static void op_stop(const struct req *r)
{
	(void)r;
	if (motor(NULL, 0, "stop", 0, 0, 0, 0, 0, 0) != 0)
		fault("ter:Action", "ws03-motor failed");
	else
		ap("<tptz:StopResponse/>");
}

static void op_home(const struct req *r)
{
	(void)r;
	if (motor(NULL, 0, "home", 0, 0, 0, 0, 0, 0) != 0)
		fault("ter:Action", "ws03-motor failed");
	else
		ap("<tptz:GotoHomePositionResponse/>");
}

static int preset_tok(const struct req *r, char *o, size_t n)
{
	if (!el_text(r->body, "PresetToken", o, n) || strlen(o) != 1 || o[0] < '0' || o[0] > '7') {
		fault("ter:NoToken", "PresetToken must be 0..7");
		return 0;
	}
	return 1;
}

static void op_getpresets(const struct req *r)
{
	(void)r;
	ap("<tptz:GetPresetsResponse>");
	for (int i = 0; i < 8; i++)
		ap("<tptz:Preset token=\"%d\"><tt:Name>Preset %d</tt:Name></tptz:Preset>", i, i);
	ap("</tptz:GetPresetsResponse>");
}

static void op_setpreset(const struct req *r)
{
	char tok[8], name[40], clean[20];
	size_t k = 0;
	if (!preset_tok(r, tok, sizeof(tok)))
		return;
	if (el_text(r->body, "PresetName", name, sizeof(name)))
		for (const char *p = name; *p && k < sizeof(clean) - 1; p++)
			if (isalnum((unsigned char)*p) || *p == '_' || *p == '-')
				clean[k++] = *p;
	clean[k] = 0;
	if (motor(NULL, 0, "preset", "save", tok, k ? clean : NULL, 0, 0, 0) != 0) {
		fault("ter:Action", "ws03-motor failed");
		return;
	}
	ap("<tptz:SetPresetResponse><tptz:PresetToken>%s</tptz:PresetToken></tptz:SetPresetResponse>", tok);
}

static void op_gotopreset(const struct req *r)
{
	char tok[8];
	if (!preset_tok(r, tok, sizeof(tok)))
		return;
	if (motor(NULL, 0, "preset", "goto", tok, 0, 0, 0, 0) != 0)
		fault("ter:Action", "ws03-motor failed");
	else
		ap("<tptz:GotoPresetResponse/>");
}

static void op_rmpreset(const struct req *r)
{
	char tok[8];
	if (!preset_tok(r, tok, sizeof(tok)))
		return;
	if (motor(NULL, 0, "preset", "del", tok, 0, 0, 0, 0) != 0)
		fault("ter:Action", "ws03-motor failed");
	else
		ap("<tptz:RemovePresetResponse/>");
}

/* ---- Imaging (-> ak_rtsp control socket) */
static void op_getimg(const struct req *r)
{
	char l[2048], b[16], c[16], s[16], sh[16], nm[24];
	const char *ir = "AUTO";
	(void)r;
	if (ctl("LIST", 1, l, sizeof(l)) != 0 || !kv(l, "isp.brightness", b, sizeof(b)) ||
	    !kv(l, "isp.contrast", c, sizeof(c)) || !kv(l, "isp.saturation", s, sizeof(s)) ||
	    !kv(l, "isp.sharpness", sh, sizeof(sh))) {
		fault("ter:Action", "ak_rtsp control socket unavailable");
		return;
	}
	if (kv(l, "night.mode", nm, sizeof(nm)))
		ir = !strcmp(nm, "day") ? "ON" : !strcmp(nm, "auto") ? "AUTO" : "OFF";
	ap("<timg:GetImagingSettingsResponse><timg:ImagingSettings><tt:Brightness>%d</tt:Brightness>"
	   "<tt:ColorSaturation>%d</tt:ColorSaturation><tt:Contrast>%d</tt:Contrast><tt:IrCutFilter>%s</tt:IrCutFilter>"
	   "<tt:Sharpness>%d</tt:Sharpness></timg:ImagingSettings></timg:GetImagingSettingsResponse>",
	   atoi(b) + 50, atoi(s) + 50, atoi(c) + 50, ir, atoi(sh) + 50);
}

static void op_imgopts(const struct req *r)
{
	(void)r;
	ap("<timg:GetOptionsResponse><timg:ImagingOptions>");
	ap("<tt:Brightness><tt:Min>0</tt:Min><tt:Max>100</tt:Max></tt:Brightness>"
	   "<tt:ColorSaturation><tt:Min>0</tt:Min><tt:Max>100</tt:Max></tt:ColorSaturation>"
	   "<tt:Contrast><tt:Min>0</tt:Min><tt:Max>100</tt:Max></tt:Contrast>"
	   "<tt:IrCutFilterModes>ON</tt:IrCutFilterModes><tt:IrCutFilterModes>OFF</tt:IrCutFilterModes>"
	   "<tt:IrCutFilterModes>AUTO</tt:IrCutFilterModes>"
	   "<tt:Sharpness><tt:Min>0</tt:Min><tt:Max>100</tt:Max></tt:Sharpness>"
	   "</timg:ImagingOptions></timg:GetOptionsResponse>");
}

static int clamp50(const char *s)
{
	int v = (int)strtod(s, NULL) - 50;
	return v < -50 ? -50 : v > 50 ? 50 : v;
}

static void op_setimg(const struct req *r)
{
	static const char *el[4][2] = { { "Brightness", "isp.brightness" }, { "ColorSaturation", "isp.saturation" },
					{ "Contrast", "isp.contrast" }, { "Sharpness", "isp.sharpness" } };
	const char *a = find_el(r->body, "ImagingSettings");
	char v[24], num[16];
	if (!a) {
		fault("ter:InvalidArgVal", "ImagingSettings required");
		return;
	}
	for (int i = 0; i < 4; i++) {
		if (el_text(a, el[i][0], v, sizeof(v))) {
			snprintf(num, sizeof(num), "%d", clamp50(v));
			if (ctl_set(el[i][1], num) != 0) {
				fault("ter:Action", "ak_rtsp SET failed");
				return;
			}
		}
	}
	if (el_text(a, "IrCutFilter", v, sizeof(v))) {
		const char *m = !strcmp(v, "ON") ? "day" : !strcmp(v, "OFF") ? "night" : !strcmp(v, "AUTO") ? "auto" : NULL;
		if (!m) {
			fault("ter:InvalidArgVal", "IrCutFilter must be ON, OFF or AUTO");
			return;
		}
		if (ctl_set("night.mode", m) != 0) {
			fault("ter:Action", "ak_rtsp SET night.mode failed");
			return;
		}
	}
	ap("<timg:SetImagingSettingsResponse/>");
}

static void op_imgstatus(const struct req *r)
{
	(void)r;
	ap("<timg:GetStatusResponse><timg:Status/></timg:GetStatusResponse>");
}

static const struct {
	const char *name;
	void (*fn)(const struct req *);
} OPS[] = {
	{ "GetSystemDateAndTime", op_datetime }, { "GetCapabilities", op_caps }, { "GetServices", op_services },
	{ "GetServiceCapabilities", op_svccaps }, { "GetDeviceInformation", op_devinfo }, { "GetScopes", op_scopes },
	{ "GetNetworkInterfaces", op_netif }, { "GetVideoSources", op_vsources }, { "GetProfiles", op_profiles },
	{ "GetProfile", op_profile }, { "GetStreamUri", op_streamuri }, { "GetSnapshotUri", op_snapuri },
	{ "GetNodes", op_nodes }, { "GetNode", op_node }, { "GetStatus", op_status },
	{ "ContinuousMove", op_cmove }, { "RelativeMove", op_rmove }, { "AbsoluteMove", op_amove },
	{ "Stop", op_stop }, { "GotoHomePosition", op_home }, { "GetPresets", op_getpresets },
	{ "SetPreset", op_setpreset }, { "GotoPreset", op_gotopreset }, { "RemovePreset", op_rmpreset },
	{ "GetImagingSettings", op_getimg }, { "GetOptions", op_imgopts }, { "SetImagingSettings", op_setimg },
};

/* --------------------------------------------------------------- HTTP/TCP */
static void send_all(int fd, const char *s, size_t n)
{
	while (n) {
		ssize_t w = send(fd, s, n, MSG_NOSIGNAL);
		if (w < 0 && errno == EINTR)
			continue;
		if (w <= 0)
			return;
		s += w;
		n -= (size_t)w;
	}
}

static void http_reply(int fd, int code, const char *ctype)
{
	char h[200];
	int l = snprintf(h, sizeof(h),
			 "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n", code,
			 code == 200 ? "OK" : code == 500 ? "Internal Server Error" : "Bad Request", ctype, on);
	send_all(fd, h, (size_t)l);
	send_all(fd, ob, on);
}

static void handle_client(int fd)
{
	static char rq[16384];
	size_t n = 0, hdr = 0, clen = 0;
	struct sockaddr_in la;
	socklen_t ll = sizeof(la);
	char host[40] = "127.0.0.1", path[96], op[48];
	struct req r;
	char *p;
	alarm(15);
	signal(SIGCHLD, SIG_DFL); /* run() waits for its own child */
	if (getsockname(fd, (struct sockaddr *)&la, &ll) == 0)
		inet_ntop(AF_INET, &la.sin_addr, host, sizeof(host));
	for (;;) {
		ssize_t k;
		if (n >= sizeof(rq) - 1)
			break;
		k = recv(fd, rq + n, sizeof(rq) - 1 - n, 0);
		if (k < 0 && errno == EINTR)
			continue;
		if (k <= 0)
			break;
		n += (size_t)k;
		rq[n] = 0;
		if (!hdr && (p = strstr(rq, "\r\n\r\n")) != NULL) {
			char *c = strcasestr(rq, "content-length:");
			hdr = (size_t)(p - rq) + 4;
			if (c && c < p)
				clen = (size_t)strtoul(c + 15, NULL, 10);
			if (clen > sizeof(rq) - 1 - hdr) {
				on = 0;
				ap("request too large");
				http_reply(fd, 400, "text/plain");
				return;
			}
		}
		if (hdr && n >= hdr + clen)
			break;
	}
	if (!hdr || strncmp(rq, "POST ", 5) != 0) {
		on = 0;
		ap("ws03-onvif: POST SOAP to /onvif/*_service\n");
		http_reply(fd, 400, "text/plain");
		return;
	}
	{
		const char *s = rq + 5, *e = strpbrk(s, " ?\r");
		size_t l = e ? (size_t)(e - s) : 0;
		if (!l || l >= sizeof(path))
			l = 0;
		memcpy(path, s, l);
		path[l] = 0;
	}
	r.body = rq + hdr;
	r.path = path;
	r.host = host;
	env_begin();
	if (strncmp(path, "/onvif/", 7) != 0) {
		fault("ter:ActionNotSupported", "unknown service path");
	} else if (!find_op(r.body, op, sizeof(op))) {
		fault("ter:ActionNotSupported", "no SOAP operation found");
	} else {
		unsigned i;
		for (i = 0; i < sizeof(OPS) / sizeof(OPS[0]); i++) {
			if (!strcmp(op, OPS[i].name)) {
				if (!strcmp(op, "GetStatus") && strstr(path, "imaging"))
					op_imgstatus(&r);
				else
					OPS[i].fn(&r);
				break;
			}
		}
		if (i == sizeof(OPS) / sizeof(OPS[0]))
			fault("ter:ActionNotSupported", "operation not supported");
	}
	ap("</env:Body></env:Envelope>");
	http_reply(fd, g_fault ? 500 : 200, "application/soap+xml; charset=utf-8");
}

/* -------------------------------------------------------- WS-Discovery */
static void probe_reply(int us, const struct sockaddr_in *to, const char *msg)
{
	char op[32], mid[100] = "", uuid[64], me[64], host[40] = "127.0.0.1", types[128];
	struct sockaddr_in la;
	socklen_t ll = sizeof(la);
	int c;
	if (!find_op(msg, op, sizeof(op)) || strcmp(op, "Probe") != 0)
		return;
	if (el_text(msg, "Types", types, sizeof(types)) && !strstr(types, "NetworkVideoTransmitter") &&
	    !strstr(types, "Device"))
		return;
	if (el_text(msg, "MessageID", mid, sizeof(mid)))
		for (char *p = mid; *p; p++)
			if (!isalnum((unsigned char)*p) && *p != ':' && *p != '-' && *p != '_' && *p != '.') {
				mid[0] = 0;
				break;
			}
	c = socket(AF_INET, SOCK_DGRAM, 0);
	if (c >= 0) {
		if (connect(c, (const struct sockaddr *)to, sizeof(*to)) == 0 &&
		    getsockname(c, (struct sockaddr *)&la, &ll) == 0)
			inet_ntop(AF_INET, &la.sin_addr, host, sizeof(host));
		close(c);
	}
	dev_uuid(uuid, sizeof(uuid));
	snprintf(me, sizeof(me), "urn:uuid:7c3d%04x-0000-4000-8000-%012lx", (unsigned)(rand() & 0xffff),
		 (unsigned long)time(NULL));
	on = 0;
	ap("<?xml version=\"1.0\" encoding=\"UTF-8\"?><s:Envelope xmlns:s=\"http://www.w3.org/2003/05/soap-envelope\""
	   " xmlns:a=\"http://schemas.xmlsoap.org/ws/2004/08/addressing\""
	   " xmlns:d=\"http://schemas.xmlsoap.org/ws/2005/04/discovery\""
	   " xmlns:dn=\"http://www.onvif.org/ver10/network/wsdl\"><s:Header><a:MessageID>%s</a:MessageID>", me);
	if (mid[0])
		ap("<a:RelatesTo>%s</a:RelatesTo>", mid);
	ap("<a:To>http://schemas.xmlsoap.org/ws/2004/08/addressing/role/anonymous</a:To>"
	   "<a:Action>http://schemas.xmlsoap.org/ws/2005/04/discovery/ProbeMatches</a:Action></s:Header><s:Body>"
	   "<d:ProbeMatches><d:ProbeMatch><a:EndpointReference><a:Address>%s</a:Address></a:EndpointReference>"
	   "<d:Types>dn:NetworkVideoTransmitter</d:Types><d:Scopes>onvif://www.onvif.org/type/video_encoder "
	   "onvif://www.onvif.org/type/ptz onvif://www.onvif.org/Profile/Streaming onvif://www.onvif.org/name/WS03 "
	   "onvif://www.onvif.org/hardware/AK3918AV130</d:Scopes>"
	   "<d:XAddrs>http://%s:%d/onvif/device_service</d:XAddrs><d:MetadataVersion>1</d:MetadataVersion>"
	   "</d:ProbeMatch></d:ProbeMatches></s:Body></s:Envelope>", uuid, host, g_http);
	sendto(us, ob, on, 0, (const struct sockaddr *)to, sizeof(*to));
}

static int udp_open(void)
{
	int s = socket(AF_INET, SOCK_DGRAM, 0), one = 1;
	struct sockaddr_in a;
	unsigned char ttl = 1, loop = 0;
	if (s < 0)
		return -1;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	setsockopt(s, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
	setsockopt(s, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons((unsigned short)g_disc);
	a.sin_addr.s_addr = htonl(INADDR_ANY);
	if (bind(s, (struct sockaddr *)&a, sizeof(a)) < 0) {
		close(s);
		return -1;
	}
	return s;
}

/* (re)join 239.255.255.250 on the iface IP; retries as the IP appears/changes */
static void udp_join(int s, in_addr_t *joined)
{
	in_addr_t ip = if_ip();
	struct ip_mreq m;
	if (ip == *joined)
		return;
	m.imr_multiaddr.s_addr = inet_addr("239.255.255.250");
	if (*joined) {
		m.imr_interface.s_addr = *joined;
		setsockopt(s, IPPROTO_IP, IP_DROP_MEMBERSHIP, &m, sizeof(m));
		*joined = 0;
	}
	if (!ip)
		return;
	m.imr_interface.s_addr = ip;
	if (setsockopt(s, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof(m)) == 0) {
		setsockopt(s, IPPROTO_IP, IP_MULTICAST_IF, &m.imr_interface, sizeof(m.imr_interface));
		*joined = ip;
	}
}

static void reap(int sig)
{
	(void)sig;
	while (waitpid(-1, NULL, WNOHANG) > 0)
		if (g_nchild > 0)
			g_nchild--;
}

int main(int argc, char **argv)
{
	int i, ls, us = -1, one = 1;
	struct sockaddr_in a;
	in_addr_t joined = 0;
	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-U")) {
			g_udp = 0;
		} else if (i + 1 < argc && !strcmp(argv[i], "-I")) {
			snprintf(g_if, sizeof(g_if), "%s", argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-p")) {
			g_http = atoi(argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-d")) {
			g_disc = atoi(argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-c")) {
			g_ctl = atoi(argv[++i]);
		} else if (i + 1 < argc && !strcmp(argv[i], "-m")) {
			snprintf(g_motor, sizeof(g_motor), "%s", argv[++i]);
		} else {
			fprintf(stderr, "usage: ws03-onvif [-I if] [-p http] [-d disc] [-c ctrl] [-m motor] [-U]\n");
			return 64;
		}
	}
	signal(SIGPIPE, SIG_IGN);
	signal(SIGCHLD, reap);
	srand((unsigned)(time(NULL) ^ getpid()));
	ls = socket(AF_INET, SOCK_STREAM, 0);
	if (ls < 0)
		return 1;
	setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons((unsigned short)g_http);
	a.sin_addr.s_addr = htonl(INADDR_ANY);
	if (bind(ls, (struct sockaddr *)&a, sizeof(a)) < 0 || listen(ls, 8) < 0) {
		perror("ws03-onvif: bind/listen");
		return 1;
	}
	if (g_udp) {
		us = udp_open();
		if (us < 0)
			perror("ws03-onvif: udp bind (discovery disabled)");
	}
	for (;;) {
		struct pollfd p[2] = { { ls, POLLIN, 0 }, { us, POLLIN, 0 } };
		int r = poll(p, us >= 0 ? 2 : 1, 2000);
		if (us >= 0)
			udp_join(us, &joined);
		if (r <= 0)
			continue;
		if (p[0].revents & POLLIN) {
			int c = accept(ls, NULL, NULL);
			if (c >= 0) {
				pid_t pid = g_nchild < MAXCHILD ? fork() : -1;
				if (pid == 0) {
					close(ls);
					if (us >= 0)
						close(us);
					handle_client(c);
					_exit(0);
				}
				if (pid > 0)
					g_nchild++;
				close(c);
			}
		}
		if (us >= 0 && (p[1].revents & POLLIN)) {
			static char dg[4096];
			struct sockaddr_in from;
			socklen_t fl = sizeof(from);
			ssize_t n = recvfrom(us, dg, sizeof(dg) - 1, 0, (struct sockaddr *)&from, &fl);
			if (n > 0) {
				dg[n] = 0;
				probe_reply(us, &from, dg);
			}
		}
	}
}
