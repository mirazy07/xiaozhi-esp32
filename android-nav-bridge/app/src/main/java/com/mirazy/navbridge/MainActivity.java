package com.mirazy.navbridge;

import android.Manifest;
import android.app.Activity;
import android.content.ComponentName;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.provider.Settings;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.widget.Toast;

import java.net.HttpURLConnection;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.Proxy;
import java.net.URL;
import java.util.Enumeration;

public class MainActivity extends Activity {
    private EditText ipInput;
    private TextView statusText;
    private final Handler uiHandler = new Handler(Looper.getMainLooper());
    private SharedPreferences sp;

    private final Runnable statusTicker = new Runnable() {
        @Override public void run() {
            refreshStatus();
            uiHandler.postDelayed(this, 2000);
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        sp = getSharedPreferences("navbridge", MODE_PRIVATE);

        ScrollView sv = new ScrollView(this);
        sv.setBackgroundColor(Color.rgb(246, 248, 251));
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        int pad = dp(16);
        root.setPadding(pad, pad, pad, pad);
        sv.addView(root);
        setContentView(sv);

        TextView title = new TextView(this);
        title.setText("副屏导航桥接 v" + NavStore.APP_VER);
        title.setTextSize(23);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setTextColor(Color.rgb(20, 30, 45));
        root.addView(title);

        TextView intro = new TextView(this);
        intro.setText("v1.2 已修复明文HTTP被系统拦截、前台服务崩溃、32KB包超长三大推送问题。装好先点③开桥接：2秒内副屏就应切到地图页。若顶部版本号不是 v1.2，请先卸载旧版再安装。");
        intro.setTextSize(13);
        intro.setTextColor(Color.rgb(70, 80, 95));
        intro.setPadding(0, dp(6), 0, dp(8));
        root.addView(intro);

        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setGravity(Gravity.CENTER_VERTICAL);
        ipInput = new EditText(this);
        ipInput.setHint("副屏 IP");
        ipInput.setSingleLine(true);
        ipInput.setText(sp.getString("board_ip", "192.168.88.181"));
        row.addView(ipInput, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));
        Button bPing = mkBtn("测试副屏连接", Color.rgb(31, 111, 235), 14);
        LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        blp.leftMargin = dp(8);
        blp.topMargin = 0;
        bPing.setLayoutParams(blp);
        row.addView(bPing);
        root.addView(row);
        bPing.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { pingBoard(); }
        });

        Button bNotif = mkBtn("① 授予「通知使用权」（读高德/百度转向文字）", Color.rgb(44, 62, 90), 15);
        root.addView(bNotif);
        bNotif.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                startActivity(new Intent(Settings.ACTION_NOTIFICATION_LISTENER_SETTINGS));
                Toast.makeText(MainActivity.this, "在列表中找到「副屏导航桥接」并打开开关", Toast.LENGTH_LONG).show();
            }
        });

        Button bPerm = mkBtn("② 授予定位权限 / 关闭电池优化限制", Color.rgb(44, 62, 90), 15);
        root.addView(bPerm);
        bPerm.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                requestPermissionsIfNeeded();
                try {
                    Intent bi = new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS,
                            Uri.parse("package:" + getPackageName()));
                    startActivity(bi);
                } catch (Exception ignored) {}
            }
        });

        Button bStart = mkBtn("③ 开启桥接推送（开启后2秒内副屏会亮地图）", Color.rgb(26, 127, 75), 17);
        root.addView(bStart);
        bStart.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { startBridge(); }
        });

        Button bTest = mkBtn("④ 推一条测试转向（验证箭头/路名，不依赖高德）", Color.rgb(31, 111, 235), 14);
        root.addView(bTest);
        bTest.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                startBridge();
                NavStore.testModeUntil = System.currentTimeMillis() + 20000;
                Toast.makeText(MainActivity.this, "接下来20秒副屏会显示：右转 268米 中山二路", Toast.LENGTH_LONG).show();
            }
        });

        Button bStop = mkBtn("停止桥接并退出副屏", Color.rgb(176, 48, 44), 15);
        root.addView(bStop);
        bStop.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                try { stopService(new Intent(MainActivity.this, BridgeService.class)); } catch (Throwable ignored) {}
                NavStore.bridgeRunning = false;
                NavStore.testModeUntil = 0L;
                NavStore.lastPushMsg = "桥接已手动停止";
                sendBoardStop();
            }
        });

        statusText = new TextView(this);
        statusText.setTextSize(13);
        statusText.setTextColor(Color.rgb(25, 35, 50));
        statusText.setBackgroundColor(Color.WHITE);
        statusText.setPadding(dp(14), dp(14), dp(14), dp(14));
        LinearLayout.LayoutParams slp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        slp.topMargin = dp(14);
        root.addView(statusText, slp);

        requestPermissionsIfNeeded();
    }

    private Button mkBtn(String text, int color, int textSize) {
        Button b = new Button(this);
        b.setText(text);
        b.setTextSize(textSize);
        b.setTextColor(Color.WHITE);
        b.setAllCaps(false);
        GradientDrawable gd = new GradientDrawable();
        gd.setColor(color);
        gd.setCornerRadius(dp(10));
        b.setBackground(gd);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        lp.topMargin = dp(10);
        b.setLayoutParams(lp);
        return b;
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density + 0.5f);
    }

    private void requestPermissionsIfNeeded() {
        if (Build.VERSION.SDK_INT >= 23) {
            java.util.List<String> need = new java.util.ArrayList<>();
            if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
                need.add(Manifest.permission.ACCESS_FINE_LOCATION);
                need.add(Manifest.permission.ACCESS_COARSE_LOCATION);
            }
            if (Build.VERSION.SDK_INT >= 33 && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED) {
                need.add(Manifest.permission.POST_NOTIFICATIONS);
            }
            if (need.size() > 0) requestPermissions(need.toArray(new String[0]), 42);
        }
    }

    private boolean isNotifAccessGranted() {
        String flat = Settings.Secure.getString(getContentResolver(), "enabled_notification_listeners");
        return flat != null && flat.contains(getPackageName());
    }

    private void startBridge() {
        String ip = ipInput.getText().toString().trim();
        if (ip.length() == 0) ip = "192.168.88.181";
        sp.edit().putString("board_ip", ip).apply();
        if (!isNotifAccessGranted()) {
            Toast.makeText(this, "提醒：尚未授予通知使用权（仍会推地图/GPS，但读不到高德转向）", Toast.LENGTH_LONG).show();
        } else {
            try {
                android.service.notification.NotificationListenerService.requestRebind(
                        new ComponentName(this, NavNotificationListener.class));
            } catch (Throwable ignored) {}
        }
        Intent i = new Intent(this, BridgeService.class);
        i.putExtra(BridgeService.EXTRA_IP, ip);
        try {
            if (Build.VERSION.SDK_INT >= 26) startForegroundService(i); else startService(i);
            Toast.makeText(this, "v" + NavStore.APP_VER + " 桥接启动中，请看下方推送统计是否每2秒增加", Toast.LENGTH_LONG).show();
        } catch (Throwable t) {
            NavStore.lastPushMsg = "系统拒绝启动桥接服务: " + t.getClass().getSimpleName() + " " + t.getMessage();
            Toast.makeText(this, "启动失败：" + t.getMessage(), Toast.LENGTH_LONG).show();
        }
    }

    private void pingBoard() {
        final String raw = ipInput.getText().toString().trim();
        NavStore.lastBoardPing = "测试中…";
        new Thread(new Runnable() {
            @Override public void run() {
                String h = raw.replace("http://", "").replace("https://", "");
                int slash = h.indexOf('/');
                if (slash >= 0) h = h.substring(0, slash);
                String base = h.contains(":") ? h : (h + ":8080");
                long t0 = System.currentTimeMillis();
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + base + "/ping").openConnection(Proxy.NO_PROXY);
                    c.setConnectTimeout(4000);
                    c.setReadTimeout(4000);
                    int code = c.getResponseCode();
                    long ms = System.currentTimeMillis() - t0;
                    NavStore.lastBoardPing = code == 200 ? ("连接成功（HTTP 200，" + ms + "ms）") : ("异常 HTTP " + code);
                } catch (Exception e) {
                    String msg = String.valueOf(e.getMessage());
                    String extra = msg.contains("Cleartext") ? "（装的是旧版！请卸载后装 v1.2）" : "（检查手机是否与副屏同一 WiFi）";
                    NavStore.lastBoardPing = "连接失败: " + e.getClass().getSimpleName() + " " + msg + extra;
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        }).start();
    }

    private void sendBoardStop() {
        String raw = ipInput.getText().toString().trim();
        String h = raw.replace("http://", "").replace("https://", "");
        int slash = h.indexOf('/');
        if (slash >= 0) h = h.substring(0, slash);
        final String base = h.contains(":") ? h : (h + ":8080");
        new Thread(new Runnable() {
            @Override public void run() {
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + base + "/stop").openConnection(Proxy.NO_PROXY);
                    c.setConnectTimeout(3000);
                    c.setReadTimeout(3000);
                    c.getResponseCode();
                } catch (Exception ignored) {
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        }).start();
    }

    private static String localPhoneIp() {
        try {
            Enumeration<NetworkInterface> ifs = NetworkInterface.getNetworkInterfaces();
            String fallback = "";
            while (ifs != null && ifs.hasMoreElements()) {
                NetworkInterface ni = ifs.nextElement();
                if (ni.isLoopback() || !ni.isUp()) continue;
                Enumeration<InetAddress> addrs = ni.getInetAddresses();
                while (addrs.hasMoreElements()) {
                    InetAddress a = addrs.nextElement();
                    if (a instanceof Inet4Address && !a.isLoopbackAddress()) {
                        String ip = a.getHostAddress();
                        if (ni.getName() != null && ni.getName().startsWith("wlan")) return ip;
                        if (fallback.length() == 0) fallback = ip;
                    }
                }
            }
            return fallback;
        } catch (Throwable t) { return ""; }
    }

    private static String subnet3(String ip) {
        if (ip == null) return "";
        String[] p = ip.trim().split("\\.");
        return p.length >= 3 ? p[0] + "." + p[1] + "." + p[2] : "";
    }

    private void refreshStatus() {
        StringBuilder sb = new StringBuilder();
        String boardHost = ipInput.getText().toString().trim().replace("http://", "").replace("https://", "");
        int slash = boardHost.indexOf('/');
        if (slash >= 0) boardHost = boardHost.substring(0, slash);
        int colon = boardHost.indexOf(':');
        if (colon >= 0) boardHost = boardHost.substring(0, colon);

        String pip = localPhoneIp();
        String bSub = subnet3(boardHost), pSub = subnet3(pip);
        sb.append("【版本】v").append(NavStore.APP_VER).append("（不是此版本说明装错包）\n");
        sb.append("通知使用权：").append(isNotifAccessGranted() ? "已开启 ✓" : "未开启 ✗（读不到高德/百度文字，但地图照推）").append('\n');
        sb.append("定位权限：").append(checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED ? "已开启 ✓" : "未开启 ✗").append('\n');
        sb.append("桥接状态：").append(NavStore.bridgeRunning ? "运行中 ✓" : "未运行").append('\n');
        sb.append("手机 WiFi IP：").append(pip.length() > 0 ? pip : "未获取（请确认手机连着 WiFi 而不是流量）").append('\n');
        if (pip.length() > 0 && bSub.length() > 0) {
            if (pSub.equals(bSub)) {
                sb.append("网段检查：一致 ✓（").append(bSub).append(".x）\n");
            } else {
                sb.append("⚠ 网段不一致！手机在 ").append(pSub).append(".x，副屏在 ").append(bSub)
                        .append(".x → 请把手机连到副屏所在的同一个 WiFi！\n");
            }
        }
        sb.append("副屏连接：").append(NavStore.lastBoardPing).append("\n\n");
        sb.append("【副屏推送统计】成功 ").append(NavStore.pushOk).append(" / 失败 ").append(NavStore.pushFail).append('\n');
        sb.append(NavStore.lastPushMsg).append("\n\n");
        sb.append("【最近导航通知解析】\n").append(NavStore.lastNotifSummary).append("\n\n");
        sb.append("【手机 GPS】\n").append(NavStore.gpsText);
        statusText.setText(sb.toString());
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (isNotifAccessGranted()) {
            try {
                android.service.notification.NotificationListenerService.requestRebind(
                        new ComponentName(this, NavNotificationListener.class));
            } catch (Throwable ignored) {}
        }
        uiHandler.removeCallbacks(statusTicker);
        uiHandler.post(statusTicker);
    }

    @Override
    protected void onPause() {
        uiHandler.removeCallbacks(statusTicker);
        super.onPause();
    }
}
