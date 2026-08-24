/*
 * jajcolor — in-place IMX219 prep for the JAJ HDMI overlay.
 *
 * video/x-bayer: black-level 16, 2x gain, gamma 2.2 (same as jaj-cam-preview)
 * video/x-raw RGBx/BGRx: per-channel gains (8.8 fixed, 256 = 1.0)
 */
#include <gst/gst.h>
#include <gst/base/gstbasetransform.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#define BL8 16

#define GST_TYPE_JAJ_COLOR (jaj_color_get_type())
G_DECLARE_FINAL_TYPE(JajColor, jaj_color, JAJ, COLOR, GstBaseTransform)

struct _JajColor {
	GstBaseTransform parent;
	gint rs, gs, bs;
	gboolean is_bayer;
	gboolean is_bgr;
	gint width, height;
};

G_DEFINE_TYPE(JajColor, jaj_color, GST_TYPE_BASE_TRANSFORM)

enum { PROP_0, PROP_R, PROP_G, PROP_B };

static uint8_t bl_lut[256];
static uint8_t gamma_lut[256];
static gboolean lut_ready;

static void build_lut(void)
{
	int i;

	for (i = 0; i < 256; i++) {
		int v = i - BL8;
		float y;

		if (v < 0)
			v = 0;
		v = (v * 512) >> 8; /* 2x, same as jaj-cam-preview */
		if (v > 255)
			v = 255;
		bl_lut[i] = (uint8_t)v;
		y = 255.0f * powf((float)i / 255.0f, 1.0f / 2.2f);
		if (y < 0)
			y = 0;
		if (y > 255)
			y = 255;
		gamma_lut[i] = (uint8_t)(y + 0.5f);
	}
	lut_ready = TRUE;
}

static void jaj_bayer8_prepare(uint8_t *p, size_t n)
{
	size_t i;

	if (!lut_ready)
		build_lut();
	for (i = 0; i < n; i++)
		p[i] = bl_lut[p[i]];
}

static void rgb_gains(uint8_t *p, size_t npix, int step, int ri, int gi, int bi,
		      int rs, int gs, int bs)
{
	size_t i;

	if (rs == 256 && gs == 256 && bs == 256)
		return;
	for (i = 0; i < npix; i++) {
		uint8_t *px = p + i * (size_t)step;
		int r = (px[ri] * rs) >> 8;
		int g = (px[gi] * gs) >> 8;
		int b = (px[bi] * bs) >> 8;

		px[ri] = (uint8_t)(r > 255 ? 255 : r);
		px[gi] = (uint8_t)(g > 255 ? 255 : g);
		px[bi] = (uint8_t)(b > 255 ? 255 : b);
	}
}

static GstStaticPadTemplate sink_tmpl = GST_STATIC_PAD_TEMPLATE(
	"sink", GST_PAD_SINK, GST_PAD_ALWAYS,
	GST_STATIC_CAPS("video/x-bayer, format=(string){rggb,bggr,grbg,gbrg}; "
			"video/x-raw, format=(string){RGBx,BGRx,RGBA,BGRA}"));

static GstStaticPadTemplate src_tmpl = GST_STATIC_PAD_TEMPLATE(
	"src", GST_PAD_SRC, GST_PAD_ALWAYS,
	GST_STATIC_CAPS("video/x-bayer, format=(string){rggb,bggr,grbg,gbrg}; "
			"video/x-raw, format=(string){RGBx,BGRx,RGBA,BGRA}"));

static void jaj_color_set_property(GObject *obj, guint id, const GValue *v, GParamSpec *pspec)
{
	JajColor *self = JAJ_COLOR(obj);

	switch (id) {
	case PROP_R:
		self->rs = g_value_get_int(v);
		break;
	case PROP_G:
		self->gs = g_value_get_int(v);
		break;
	case PROP_B:
		self->bs = g_value_get_int(v);
		break;
	default:
		G_OBJECT_WARN_INVALID_PROPERTY_ID(obj, id, pspec);
	}
}

static void jaj_color_get_property(GObject *obj, guint id, GValue *v, GParamSpec *pspec)
{
	JajColor *self = JAJ_COLOR(obj);

	switch (id) {
	case PROP_R:
		g_value_set_int(v, self->rs);
		break;
	case PROP_G:
		g_value_set_int(v, self->gs);
		break;
	case PROP_B:
		g_value_set_int(v, self->bs);
		break;
	default:
		G_OBJECT_WARN_INVALID_PROPERTY_ID(obj, id, pspec);
	}
}

static gboolean jaj_color_set_caps(GstBaseTransform *trans, GstCaps *incaps, GstCaps *outcaps)
{
	JajColor *self = JAJ_COLOR(trans);
	GstStructure *s = gst_caps_get_structure(incaps, 0);
	const gchar *name = gst_structure_get_name(s);
	const gchar *fmt = gst_structure_get_string(s, "format");

	self->is_bayer = (g_strcmp0(name, "video/x-bayer") == 0);
	self->is_bgr = (fmt && (fmt[0] == 'B' || fmt[0] == 'b'));
	gst_structure_get_int(s, "width", &self->width);
	gst_structure_get_int(s, "height", &self->height);
	(void)outcaps;
	return TRUE;
}

static GstFlowReturn jaj_color_transform_ip(GstBaseTransform *trans, GstBuffer *buf)
{
	JajColor *self = JAJ_COLOR(trans);
	GstMapInfo map;

	if (!gst_buffer_map(buf, &map, GST_MAP_READWRITE))
		return GST_FLOW_ERROR;
	if (self->is_bayer) {
		jaj_bayer8_prepare(map.data, map.size);
	} else {
		size_t npix = (size_t)self->width * (size_t)self->height;
		int ri = self->is_bgr ? 2 : 0;
		int bi = self->is_bgr ? 0 : 2;
		size_t i;

		if (!lut_ready)
			build_lut();
		if (npix * 4 <= map.size) {
			for (i = 0; i < npix * 4; i++)
				map.data[i] = gamma_lut[map.data[i]];
			rgb_gains(map.data, npix, 4, ri, 1, bi, self->rs, self->gs, self->bs);
		}
	}
	gst_buffer_unmap(buf, &map);
	return GST_FLOW_OK;
}

static void jaj_color_class_init(JajColorClass *klass)
{
	GObjectClass *gobject_class = G_OBJECT_CLASS(klass);
	GstElementClass *element_class = GST_ELEMENT_CLASS(klass);
	GstBaseTransformClass *trans_class = GST_BASE_TRANSFORM_CLASS(klass);

	gobject_class->set_property = jaj_color_set_property;
	gobject_class->get_property = jaj_color_get_property;
	g_object_class_install_property(
		gobject_class, PROP_R,
		g_param_spec_int("r", "R gain", "Red gain in 8.8 fixed (256=1.0)", 16, 1024, 256,
				 G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(
		gobject_class, PROP_G,
		g_param_spec_int("g", "G gain", "Green gain in 8.8 fixed (256=1.0)", 16, 1024, 256,
				 G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS));
	g_object_class_install_property(
		gobject_class, PROP_B,
		g_param_spec_int("b", "B gain", "Blue gain in 8.8 fixed (256=1.0)", 16, 1024, 256,
				 G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS));

	gst_element_class_set_static_metadata(element_class, "JAJ IMX219 color prep",
					      "Filter/Effect/Video",
					      "Black-level/gamma for Bayer, RGB channel gains",
					      "ARK Electronics");
	gst_element_class_add_static_pad_template(element_class, &sink_tmpl);
	gst_element_class_add_static_pad_template(element_class, &src_tmpl);
	trans_class->set_caps = jaj_color_set_caps;
	trans_class->transform_ip = jaj_color_transform_ip;
}

static void jaj_color_init(JajColor *self)
{
	self->rs = 256;
	self->gs = 256;
	self->bs = 256;
	self->is_bayer = TRUE;
	/* Copy off the V4L2 mmap buffer so CSI is not stalled. */
	gst_base_transform_set_in_place(GST_BASE_TRANSFORM(self), FALSE);
	gst_base_transform_set_passthrough(GST_BASE_TRANSFORM(self), FALSE);
}

static gboolean plugin_init(GstPlugin *plugin)
{
	return gst_element_register(plugin, "jajcolor", GST_RANK_NONE, GST_TYPE_JAJ_COLOR);
}

#ifndef PACKAGE
#define PACKAGE "jajcolor"
#endif

GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, jajcolor, "JAJ IMX219 color prep", plugin_init,
		  "1.0", "LGPL", "ark-jaj-modalix-demo", "https://github.com/ARK-Electronics/ark-jaj-modalix-demo")
