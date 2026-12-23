package com.mirazy.navbridge;

import org.json.JSONArray;

import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;

/** 与副屏 nav_ble.cc 一一对应的 BLE 二进制显示投影编码（little-endian + CRC16-CCITT-FALSE） */
public class BleProtocol {
    public static final String SERVICE_UUID_STR = "7e57b000-b50c-4b6a-9c57-40a54e8e1000";
    public static final String RX_UUID_STR      = "7e57b001-b50c-4b6a-9c57-40a54e8e1001";
    public static final String TX_UUID_STR      = "7e57b002-b50c-4b6a-9c57-40a54e8e1002";
    public static final String CCC_UUID_STR     = "00002902-0000-1000-8000-00805f9b34fb";
    public static final String DEV_NAME         = "Nav35B";

    public static final byte TYPE_CONN = 0x01;
    public static final byte TYPE_HB   = 0x02;
    public static final byte TYPE_SNAP = 0x10;
    public static final byte TYPE_ROUTE= 0x11;
    public static final byte TYPE_MAP  = 0x14;

    public static int crc16(byte[] data, int off, int len) {
        int crc = 0xFFFF;
        for (int i = 0; i < len; i++) {
            crc ^= (data[off + i] & 0xff) << 8;
            for (int b = 0; b < 8; b++) {
                if ((crc & 0x8000) != 0) crc = ((crc << 1) ^ 0x1021) & 0xffff;
                else crc = (crc << 1) & 0xffff;
            }
        }
        return crc & 0xffff;
    }

    private static void putU16(byte[] b, int off, int v) {
        b[off] = (byte) (v & 0xff);
        b[off + 1] = (byte) ((v >> 8) & 0xff);
    }

    /** 单帧封装 */
    public static byte[] makeFrame(byte type, int flags, int seq, int offset, int totalLen,
                                   byte[] src, int srcOff, int len) {
        byte[] f = new byte[10 + len + 2];
        f[0] = (byte) 0xB7;
        f[1] = 1;
        f[2] = type;
        f[3] = (byte) flags;
        putU16(f, 4, seq);
        putU16(f, 6, offset);
        putU16(f, 8, totalLen);
        if (len > 0) System.arraycopy(src, srcOff, f, 10, len);
        int crc = crc16(f, 0, 10 + len);
        putU16(f, 10 + len, crc);
        return f;
    }

    public static int turnCode(String turn) {
        if ("left".equals(turn)) return 1;
        if ("right".equals(turn)) return 2;
        if ("uturn".equals(turn)) return 3;
        if ("arrive".equals(turn)) return 4;
        return 0;
    }

    /** Snapshot payload: 16B 固定头 + road UTF-8（与固件 nav_ble.cc 0x10 完全一致） */
    public static byte[] packSnapshot(String turn, int dist, int speed, int alt, int temp,
                                      boolean hasTemp, float hdg, float mpp, String road, boolean stop) {
        String rs = road == null ? "" : road;
        byte[] rb = rs.getBytes(StandardCharsets.UTF_8);
        int charCut = rs.length();
        while (rb.length > 60 && charCut > 0) {
            charCut--;
            rb = rs.substring(0, charCut).getBytes(StandardCharsets.UTF_8);
        }
        byte[] p = new byte[16 + rb.length];
        p[0] = 1;
        p[1] = (byte) turnCode(turn);
        int flags = (hasTemp ? 1 : 0) | (stop ? 2 : 0);
        p[2] = (byte) flags;
        putU16(p, 3, Math.max(0, Math.min(65535, dist)));
        putU16(p, 5, Math.max(0, Math.min(65535, speed)));
        putU16(p, 7, alt & 0xffff);
        putU16(p, 9, temp & 0xffff);
        int hc = ((Math.round(hdg * 100)) % 36000 + 36000) % 36000;
        putU16(p, 11, hc);
        int mp = Math.round(mpp * 100);
        putU16(p, 13, mp);
        p[15] = (byte) rb.length;
        System.arraycopy(rb, 0, p, 16, rb.length);
        return p;
    }

    /** RouteGeometry payload: [rev, count, mpp_x100 u16, hdg_cdeg u16] + count 组 (i16 dx, i16 dy) */
    public static byte[] packRoute(int[] xyFlatPairs, int pairCount, float hdg, float mpp) {
        int cnt = Math.min(120, Math.max(0, pairCount));
        byte[] p = new byte[6 + cnt * 4];
        p[0] = 1;
        p[1] = (byte) cnt;
        putU16(p, 2, Math.round(mpp * 100));
        putU16(p, 4, ((Math.round(hdg * 100)) % 36000 + 36000) % 36000);
        for (int i = 0; i < cnt; i++) {
            putU16(p, 6 + i * 4, xyFlatPairs[i * 2] & 0xffff);
            putU16(p, 8 + i * 4, xyFlatPairs[i * 2 + 1] & 0xffff);
        }
        return p;
    }

    /** 精确版 MapScene 封装：[rev, road_cnt] + 有效道路 [cls, n, n 组 (i16 dx, i16 dy)] */
    public static byte[] packMapScene(JSONArray roadsJson) {
        ByteArrayOutputStream bos = new ByteArrayOutputStream();
        ByteArrayOutputStream body = new ByteArrayOutputStream();
        int count = 0;
        for (int r = 0; r < roadsJson.length() && count < 40; r++) {
            try {
                org.json.JSONObject obj = roadsJson.getJSONObject(r);
                JSONArray pArr = obj.optJSONArray("p");
                if (pArr == null) continue;
                int n = Math.min(56, pArr.length() / 2);
                if (n < 2) continue;
                int cls = Math.max(1, Math.min(4, obj.optInt("c", 1)));
                body.write(cls & 0xff);
                body.write(n & 0xff);
                for (int j = 0; j < n; j++) {
                    int x = pArr.getInt(j * 2);
                    int y = pArr.getInt(j * 2 + 1);
                    body.write(x & 0xff);
                    body.write((x >> 8) & 0xff);
                    body.write(y & 0xff);
                    body.write((y >> 8) & 0xff);
                }
                count++;
            } catch (Exception ignored) {}
        }
        bos.write(1);
        bos.write(count);
        byte[] bb = body.toByteArray();
        bos.write(bb, 0, bb.length);
        return bos.toByteArray();
    }
}
