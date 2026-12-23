package com.mirazy.navbridge;

import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** 从高德/百度等导航通知文本中提取转向、距离、中文路名、预计到达时间 */
public class NavParser {
    public static class Result {
        public String turn = "straight"; // left / right / straight / uturn / arrive
        public int dist = 300;           // 米
        public String road = "";         // 中文路名
        public String eta = "";          // HH:MM
        public String pkg = "";
        public String raw = "";
        public long ts = 0L;
    }

    private static final Pattern P_DIST_MANEUVER = Pattern.compile(
            "(\\d+(?:\\.\\d+)?)\\s*(公里|千米|km|KM|Km|米|m|M)\\s*(?:后|之后|后，|,|，|：|:)?\\s*(左转|右转|向左转|向右转|左前方|右前方|掉头|调头|靠左|靠右|进入|驶入|直行)");
    private static final Pattern P_QIANFANG_DIST = Pattern.compile(
            "(?:前方|距|距离)\\s*(\\d+(?:\\.\\d+)?)\\s*(公里|千米|km|KM|Km|米|m|M)");
    private static final Pattern P_ROAD1 = Pattern.compile(
            "(?:进入|驶入|转入|行驶至|沿|沿着|前往)\\s*([\\u4e00-\\u9fa5A-Za-z0-9]{1,12}(?:路|街|大道|巷|桥|高速|公路|环线|隧道|辅路|道))");
    private static final Pattern P_ROAD2 = Pattern.compile(
            "([\\u4e00-\\u9fa5]{2,10}(?:路|街|大道|巷|高速|环线|隧道))");
    private static final Pattern P_TIME = Pattern.compile("(?<!\\d)([01]?\\d|2[0-3]):([0-5]\\d)(?!\\d)");
    private static final Pattern P_NAV_KEYWORD = Pattern.compile(
            "左转|右转|掉头|调头|直行|进入|驶入|导航|剩余|前方|公里|米后|到达|出口|匝道|沿|行驶");

    public static boolean isNavigationText(String text) {
        if (text == null || text.length() == 0) return false;
        return P_NAV_KEYWORD.matcher(text).find();
    }

    public static Result parse(String pkg, String text) {
        if (text == null) return null;
        text = text.replaceAll("\\s+", " ").trim();
        if (!isNavigationText(text)) return null;

        Result r = new Result();
        r.pkg = pkg == null ? "" : pkg;
        r.ts = System.currentTimeMillis();
        r.raw = text.length() > 120 ? text.substring(0, 120) : text;

        // 1) 优先从「X米/X公里后 某动作」精确匹配距离与转向
        Matcher m = P_DIST_MANEUVER.matcher(text);
        if (m.find()) {
            double v = Double.parseDouble(m.group(1));
            String unit = m.group(2);
            int meters = (int) Math.round((unit.equals("米") || unit.equals("m") || unit.equals("M")) ? v : v * 1000.0);
            if (meters >= 0) r.dist = Math.min(meters, 99999);
            r.turn = maneuverToTurn(m.group(3));
        } else {
            // 没有直接“米后转弯”句式时，优先看标题段（| 之前的部分通常标题在前）
            String head = text.split("\\|")[0];
            String t1 = detectTurnKeyword(head);
            if (t1 == null) t1 = detectTurnKeyword(text);
            if (t1 != null) r.turn = t1;
            Matcher q = P_QIANFANG_DIST.matcher(text);
            if (q.find()) {
                double v = Double.parseDouble(q.group(1));
                String unit = q.group(2);
                int meters = (int) Math.round((unit.equals("米") || unit.equals("m") || unit.equals("M")) ? v : v * 1000.0);
                r.dist = Math.min(meters, 99999);
            }
        }

        // 2) 中文路名提取
        Matcher mr = P_ROAD1.matcher(text);
        if (mr.find()) {
            r.road = cleanRoad(mr.group(1));
        } else {
            Matcher mr2 = P_ROAD2.matcher(text);
            while (mr2.find()) {
                String cand = cleanRoad(mr2.group(1));
                if (!isBadRoad(cand)) { r.road = cand; break; }
            }
        }

        // 3) 预计到达时间 HH:MM
        Matcher mt = P_TIME.matcher(text);
        if (mt.find()) {
            r.eta = String.format("%02d:%s", Integer.parseInt(mt.group(1)), mt.group(2));
        }
        return r;
    }

    private static String maneuverToTurn(String s) {
        if (s == null) return "straight";
        if (s.contains("掉头") || s.contains("调头")) return "uturn";
        if (s.contains("左转") || s.contains("左前方") || s.contains("向左")) return "left";
        if (s.contains("右转") || s.contains("右前方") || s.contains("向右")) return "right";
        return "straight";
    }

    private static String detectTurnKeyword(String s) {
        if (s.contains("掉头") || s.contains("调头")) return "uturn";
        if (s.contains("左转") || s.contains("左前方")) return "left";
        if (s.contains("右转") || s.contains("右前方")) return "right";
        if (s.contains("到达目的地") || s.contains("到达终点")) return "arrive";
        return null;
    }

    private static boolean isBadRoad(String s) {
        if (s == null || s.length() < 3) return true;
        return s.contains("公里") || s.contains("剩余") || s.contains("前方") || s.contains("大约") || s.contains("距离");
    }

    private static String cleanRoad(String s) {
        if (s == null) return "";
        String out = s.replace("行驶方向", "").trim();
        // 去掉前缀常见动词残留
        out = out.replaceAll("^(进入|驶入|转入|沿|前往)", "");
        if (isBadRoad(out)) return "";
        return out.length() > 14 ? out.substring(0, 14) : out;
    }
}
