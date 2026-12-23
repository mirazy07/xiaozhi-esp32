package com.mirazy.navbridge;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/** 直连高德 Web 服务 API（无需服务器）：POI 搜索、骑行/驾车/步行算路、本地路线推进与偏航检测 */
public class AmapNav {

    public static class Poi {
        public String name = "";
        public String addr = "";
        public double lonGcj = 0, latGcj = 0;
    }

    public static class StepInfo {
        public int turnType = 0; // 0 straight/经过, 1 left, 2 right, 3 uturn, 4 arrive
        public double endM = 0;  // 距路线起点的累计米数（转弯动作发生在本 step 终点路口）
        public String road = "";
    }

    public static class RoutePlan {
        public String name = "";
        public String mode = "bike";
        public double[] lats = new double[0];
        public double[] lons = new double[0];
        public double[] cum = new double[0];
        public double totalM = 0;
        public int totalDurS = 0;
        public List<StepInfo> steps = new ArrayList<>();
    }

    private static byte[] httpGet(String urlStr) throws Exception {
        HttpURLConnection c = null;
        try {
            c = (HttpURLConnection) new URL(urlStr).openConnection();
            c.setConnectTimeout(10000);
            c.setReadTimeout(15000);
            c.setRequestProperty("User-Agent", "NavBridge/2.0 (Android)");
            int code = c.getResponseCode();
            InputStream in = code >= 200 && code < 300 ? c.getInputStream() : c.getErrorStream();
            if (in == null) throw new Exception("HTTP " + code);
            ByteArrayOutputStream bos = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            int r;
            while ((r = in.read(buf)) != -1) bos.write(buf, 0, r);
            in.close();
            return bos.toByteArray();
        } finally {
            if (c != null) c.disconnect();
        }
    }

    private static String safeStr(JSONObject o, String k) {
        Object v = o.opt(k);
        if (v == null) return "";
        if (v instanceof JSONArray) return ((JSONArray) v).length() > 0 ? String.valueOf(((JSONArray) v).opt(0)) : "";
        return String.valueOf(v);
    }

    public static List<Poi> searchPoi(String key, String keyword) throws Exception {
        String u = "https://restapi.amap.com/v3/place/text?key=" + URLEncoder.encode(key, "UTF-8")
                + "&keywords=" + URLEncoder.encode(keyword, "UTF-8") + "&offset=8&page=1&extensions=base";
        String body = new String(httpGet(u), StandardCharsets.UTF_8);
        JSONObject root = new JSONObject(body);
        if (!"1".equals(root.optString("status"))) {
            throw new Exception("高德搜索失败: " + root.optString("info") + " (code " + root.optString("infocode") + ") — 请确认 Key 类型是「Web服务」");
        }
        List<Poi> out = new ArrayList<>();
        JSONArray arr = root.optJSONArray("pois");
        if (arr != null) {
            for (int i = 0; i < arr.length() && out.size() < 8; i++) {
                JSONObject o = arr.optJSONObject(i);
                if (o == null) continue;
                String loc = o.optString("location", "");
                String[] parts = loc.split(",");
                if (parts.length != 2) continue;
                Poi p = new Poi();
                p.name = o.optString("name", "");
                p.addr = safeStr(o, "address");
                p.lonGcj = Double.parseDouble(parts[0]);
                p.latGcj = Double.parseDouble(parts[1]);
                out.add(p);
            }
        }
        return out;
    }

    private static void appendPolyline(List<double[]> ptsLL, String polylineStr) {
        if (polylineStr == null || polylineStr.length() == 0) return;
        String[] segs = polylineStr.split(";");
        for (String s : segs) {
            String[] xy = s.split(",");
            if (xy.length != 2) continue;
            try {
                double gcjLon = Double.parseDouble(xy[0]);
                double gcjLat = Double.parseDouble(xy[1]);
                double[] wgs = ChinaCoord.gcjToWgs(gcjLon, gcjLat);
                int sz = ptsLL.size();
                if (sz > 0) {
                    double[] last = ptsLL.get(sz - 1);
                    if (Math.hypot(last[0] - wgs[0], last[1] - wgs[1]) < 0.000001) continue;
                }
                ptsLL.add(wgs);
            } catch (Exception ignored) {}
        }
    }

    /** mode: bike / car / walk。终点坐标传 GCJ-02（高德 POI 坐标），起点传 GPS WGS84 */
    public static RoutePlan planRoute(String key, String mode, double oLatWgs, double oLonWgs,
                                      double dLonGcj, double dLatGcj, String destLabel) throws Exception {
        double[] oGcj = ChinaCoord.wgsToGcj(oLonWgs, oLatWgs);
        String origin = String.format(Locale.US, "%.6f,%.6f", oGcj[0], oGcj[1]);
        String dest = String.format(Locale.US, "%.6f,%.6f", dLonGcj, dLatGcj);
        String url;
        if ("car".equals(mode)) {
            url = "https://restapi.amap.com/v3/direction/driving?key=" + URLEncoder.encode(key, "UTF-8")
                    + "&origin=" + origin + "&destination=" + dest + "&strategy=10&extensions=base";
        } else if ("walk".equals(mode)) {
            url = "https://restapi.amap.com/v3/direction/walking?key=" + URLEncoder.encode(key, "UTF-8")
                    + "&origin=" + origin + "&destination=" + dest;
        } else {
            url = "https://restapi.amap.com/v4/direction/bicycling?key=" + URLEncoder.encode(key, "UTF-8")
                    + "&origin=" + origin + "&destination=" + dest;
        }

        String body = new String(httpGet(url), StandardCharsets.UTF_8);
        JSONObject root = new JSONObject(body);
        JSONArray paths = null;
        if (root.has("errcode")) {
            int ec = root.optInt("errcode", -1);
            if (ec != 0) {
                String em = root.optString("errmsg", "");
                throw new Exception("高德骑行算路失败: " + em + " (errcode " + ec + ")" + keyHint(ec));
            }
            JSONObject data = root.optJSONObject("data");
            if (data != null) paths = data.optJSONArray("paths");
        } else {
            if (!"1".equals(root.optString("status"))) {
                String info = root.optString("info", "");
                String ic = root.optString("infocode", "");
                throw new Exception("高德算路失败: " + info + " (infocode " + ic + ")" + keyHint(Integer.parseInt(ic.matches("\\d+") ? ic : "0")));
            }
            JSONObject route = root.optJSONObject("route");
            if (route != null) paths = route.optJSONArray("paths");
        }
        if (paths == null || paths.length() == 0) {
            throw new Exception("高德未返回可用路线（起点与终点距离过近或无路网可达）");
        }

        JSONObject path0 = paths.getJSONObject(0);
        RoutePlan rp = new RoutePlan();
        rp.mode = mode;
        rp.name = destLabel != null && destLabel.length() > 0 ? destLabel : "目的地";
        rp.totalDurS = (int) path0.optDouble("duration", 600);

        JSONArray stepsArr = path0.optJSONArray("steps");
        List<double[]> allPts = new ArrayList<>();
        if (stepsArr != null) {
            for (int i = 0; i < stepsArr.length(); i++) {
                JSONObject so = stepsArr.optJSONObject(i);
                if (so == null) continue;
                int before = allPts.size();
                appendPolyline(allPts, so.optString("polyline", ""));
                int lastIdx = allPts.size() - 1;

                StepInfo st = new StepInfo();
                String action = safeStr(so, "action");
                String inst = so.optString("instruction", "");
                String combined = action + " " + inst;
                if (combined.contains("掉头") || combined.contains("调头")) st.turnType = 3;
                else if (combined.contains("左转") || combined.contains("左前方")) st.turnType = 1;
                else if (combined.contains("右转") || combined.contains("右前方")) st.turnType = 2;
                else st.turnType = 0;

                String r = so.optString("road", "");
                // 优先提取“进入XX路”的目标路名（转弯后要走的路更直观）
                int pEnter = inst.indexOf("进入");
                if (pEnter >= 0) {
                    String after = inst.substring(pEnter + 2).replaceAll("[，,。;；\\s].*$", "");
                    if (after.length() >= 2 && after.length() <= 14) r = after;
                }
                if (r == null) r = "";
                st.road = r;
                // endM 稍后根据全局 cum 计算
                st.endM = -Math.max(0, lastIdx); // 暂存负的最后点下标，后面换算成米
                if (i == stepsArr.length() - 1 && st.turnType == 0) st.turnType = 4;
                rp.steps.add(st);
                if (lastIdx < before) {
                    // 本 step 无独立新坐标点：使用上一个点下标
                    st.endM = -Math.max(0, before - 1);
                }
            }
        }

        if (allPts.size() < 2) {
            // 极少数接口未返回 polyline 时，直接直线连接起终点兜底
            allPts.clear();
            allPts.add(new double[]{oLonWgs, oLatWgs});
            double[] dw = ChinaCoord.gcjToWgs(dLonGcj, dLatGcj);
            allPts.add(dw);
            if (rp.steps.isEmpty()) {
                StepInfo st = new StepInfo(); st.turnType = 4; st.endM = 0; rp.steps.add(st);
            }
        }

        int n = allPts.size();
        rp.lons = new double[n];
        rp.lats = new double[n];
        rp.cum = new double[n];
        double mLon = 111320.0 * Math.cos(Math.toRadians(allPts.get(0)[1]));
        for (int i = 0; i < n; i++) {
            rp.lons[i] = allPts.get(i)[0];
            rp.lats[i] = allPts.get(i)[1];
            if (i > 0) {
                rp.cum[i] = rp.cum[i - 1] + Math.hypot((rp.lons[i] - rp.lons[i - 1]) * mLon, (rp.lats[i] - rp.lats[i - 1]) * 110574.0);
            }
        }
        rp.totalM = rp.cum[n - 1];
        for (StepInfo st : rp.steps) {
            int idx = (int) Math.round(-st.endM);
            if (idx < 0) idx = 0;
            if (idx >= n) idx = n - 1;
            st.endM = rp.cum[idx];
        }
        if (rp.steps.size() > 0) rp.steps.get(rp.steps.size() - 1).endM = rp.totalM;
        if (rp.totalDurS <= 0) rp.totalDurS = (int) Math.max(60, rp.totalM / 5.0);
        return rp;
    }

    private static String keyHint(int code) {
        if (code == 10001 || code == 10009 || code == 10044) return "（请确认填的是「Web服务」平台的 Key，不是 JS API 或 Android 平台的 Key）";
        if (code == 10003 || code == 10019 || code == 10020) return "（高德 Key 配额或并发受限，请查看高德控制台配额）";
        return "";
    }

    private static double bearingDeg(double lon1, double lat1, double lon2, double lat2) {
        double mLon = 111320.0 * Math.cos(Math.toRadians((lat1 + lat2) * 0.5));
        double dx = (lon2 - lon1) * mLon;
        double dy = (lat2 - lat1) * 110574.0;
        double d = Math.toDegrees(Math.atan2(dx, dy));
        return (d % 360 + 360) % 360;
    }

    /** 本地路线推进器（对应 moto-gps NavCore 的投影/距离/偏航职责的轻量版） */
    public static class Tracker {
        public RoutePlan plan;
        public double lastProgressM = 0;
        public int snapIdx = 0;
        public int offRouteCount = 0;
        public int rerouteCount = 0;

        public Tracker(RoutePlan p) { this.plan = p; }

        public static class Out {
            public String turn = "straight";
            public int dist = 0;
            public String road = "";
            public String eta = "";
            public float hdg = 0;
            public float mpp = 2.2f;
            public int[] xy = new int[0]; // [dx1,dy1,...] 相对骑手当前经纬度的米制偏移
            public int pairCount = 0;
            public double remainingM = 0;
            public double progressM = 0;
            public double crossTrackM = 0;
            public boolean arrived = false;
        }

        public Out update(double lat, double lon, float gpsHdg, boolean hasBearing, float speedKmh) {
            Out o = new Out();
            int n = plan.lons.length;
            if (n < 2) return o;

            double mLon = 111320.0 * Math.cos(Math.toRadians(lat));
            double mLat = 110574.0;
            double prx = lon * mLon, pry = lat * mLat;

            int iStart = Math.max(0, snapIdx - 4);
            int iEnd = Math.min(n - 2, snapIdx + 220);
            double bestD2 = 1e30;
            int bestI = snapIdx;
            double bestT = 0;
            for (int i = iStart; i <= iEnd; i++) {
                double ax = plan.lons[i] * mLon, ay = plan.lats[i] * mLat;
                double bx = plan.lons[i + 1] * mLon, by = plan.lats[i + 1] * mLat;
                double vx = bx - ax, vy = by - ay;
                double len2 = vx * vx + vy * vy;
                double t = len2 < 1e-6 ? 0 : ((prx - ax) * vx + (pry - ay) * vy) / len2;
                t = Math.max(0.0, Math.min(1.0, t));
                double cx = ax + vx * t, cy = ay + vy * t;
                double d2 = (prx - cx) * (prx - cx) + (pry - cy) * (pry - cy);
                if (d2 < bestD2) { bestD2 = d2; bestI = i; bestT = t; }
            }
            double crossM = Math.sqrt(bestD2);
            double progress = plan.cum[bestI] + (plan.cum[bestI + 1] - plan.cum[bestI]) * bestT;
            if (progress < lastProgressM - 10.0 && crossM < 40.0) {
                progress = Math.max(lastProgressM - 2.0, 0.0);
            }
            if (progress > lastProgressM) lastProgressM = progress;
            if (bestI > snapIdx) snapIdx = bestI;

            o.progressM = lastProgressM;
            o.remainingM = Math.max(0.0, plan.totalM - lastProgressM);
            o.crossTrackM = crossM;
            if (crossM > 48.0) offRouteCount++; else offRouteCount = Math.max(0, offRouteCount - 1);

            // 下一个真正转向路口（跳过中间直行经过路段）
            StepInfo next = null;
            for (StepInfo st : plan.steps) {
                if (st.endM > lastProgressM + 6.0 && st.turnType != 0) { next = st; break; }
            }
            double turnDist;
            if (next != null) {
                turnDist = Math.max(0.0, next.endM - lastProgressM);
                o.turn = turnStr(next.turnType);
                o.road = next.road;
            } else {
                o.turn = "arrive";
                turnDist = o.remainingM;
                o.road = plan.name != null && plan.name.length() <= 10 ? plan.name : "";
            }
            if (o.remainingM < 35.0) {
                o.arrived = true;
                o.turn = "arrive";
                turnDist = o.remainingM;
            }
            o.dist = (int) Math.round(turnDist);
            o.eta = calcEta(o.remainingM, plan.totalM, plan.totalDurS);

            // 航向：移动中优先 GPS 航向，静止时取前方 25m 路线方向（保证静止不漂移）
            if (speedKmh > 3.0f && hasBearing) {
                o.hdg = gpsHdg;
            } else {
                double targetCum = Math.min(plan.totalM, lastProgressM + 25.0);
                int k = bestI;
                while (k < n - 1 && plan.cum[k] < targetCum) k++;
                double plon = plan.lons[bestI] + (plan.lons[bestI + 1] - plan.lons[bestI]) * bestT;
                double plat = plan.lats[bestI] + (plan.lats[bestI + 1] - plan.lats[bestI]) * bestT;
                o.hdg = (float) bearingDeg(plon, plat, plan.lons[k], plan.lats[k]);
            }

            // 前方局部白线窗口：投影点起步，向前最多 1.4km、最多 110 个点
            double plon0 = plan.lons[bestI] + (plan.lons[bestI + 1] - plan.lons[bestI]) * bestT;
            double plat0 = plan.lats[bestI] + (plan.lats[bestI + 1] - plan.lats[bestI]) * bestT;
            List<int[]> rel = new ArrayList<>();
            rel.add(new int[]{0, 0});
            int count = 1;
            int lastTaken = bestI;
            for (int j = bestI + 1; j < n; j++) {
                if (plan.cum[j] - lastProgressM > 1400.0 && count >= 6) {
                    // 把窗口终点前一点带上即可
                    if (lastTaken < j - 1) {
                        int ex = (int) Math.round((plan.lons[j - 1] - lon) * mLon);
                        int ey = (int) Math.round((plan.lats[j - 1] - lat) * mLat);
                        rel.add(new int[]{ex, ey});
                        count++;
                        lastTaken = j - 1;
                    }
                    break;
                }
                // 近处密、远处疏
                double segAhead = plan.cum[j] - lastProgressM;
                int stride = segAhead < 300 ? 1 : (segAhead < 700 ? 2 : 4);
                if ((j - bestI) % stride != 0 && j != n - 1) continue;
                int dx = (int) Math.round((plan.lons[j] - lon) * mLon);
                int dy = (int) Math.round((plan.lats[j] - lat) * mLat);
                int[] prev = rel.get(rel.size() - 1);
                if (prev[0] == dx && prev[1] == dy) continue;
                rel.add(new int[]{dx, dy});
                count++;
                lastTaken = j;
                if (count >= 110) break;
            }
            if (count == 1) {
                // 路线终点就在脚下，取下一个原始点画一小段
                int j = Math.min(n - 1, bestI + 1);
                int dx = (int) Math.round((plan.lons[j] - lon) * mLon);
                int dy = (int) Math.round((plan.lats[j] - lat) * mLat);
                rel.add(new int[]{dx, dy});
                count++;
            }
            o.pairCount = Math.min(count, 120);
            o.xy = new int[o.pairCount * 2];
            for (int i = 0; i < o.pairCount; i++) {
                o.xy[i * 2] = rel.get(i)[0];
                o.xy[i * 2 + 1] = rel.get(i)[1];
            }
            return o;
        }

        private static String turnStr(int t) {
            if (t == 1) return "left";
            if (t == 2) return "right";
            if (t == 3) return "uturn";
            if (t == 4) return "arrive";
            return "straight";
        }

        private static String calcEta(double remM, double totalM, int totalDurS) {
            try {
                double ratio = totalM > 1 ? Math.min(1.0, remM / totalM) : 0;
                long etaMs = System.currentTimeMillis() + (long) (totalDurS * ratio * 1000L);
                return new SimpleDateFormat("HH:mm", Locale.CHINA).format(new Date(etaMs));
            } catch (Exception e) {
                return "";
            }
        }
    }
}
