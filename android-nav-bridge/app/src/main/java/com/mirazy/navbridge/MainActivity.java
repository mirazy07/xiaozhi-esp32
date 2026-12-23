package com.mirazy.navbridge;

import android.Manifest;
import android.app.Activity;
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
import java.net.URL;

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
        int pad = dp(18);
        root.setPadding(pad, pad, pad, pad);
        sv.addView(root);
        setContentView(sv);

        TextView title = new TextView(this);
        title.setText("副屏导航桥接（高德 / 百度）");
        title.setTextSize(22);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        title.setTextColor(Color.rgb(20, 30, 45));
        root.addView(title);

        TextView intro = new TextView(this);
        intro.setText("用法：本应用开启桥接后，你在高德地图或百度地图里正常发起导航即可。桥接自动读取导航通知（转向/距离/中文路名）并结合手机 GPS 车速、海拔、周边真实道路，每 2 秒推给副屏（192.168.88.181）。不用装 MacroDroid，也不用一直亮着这个页面。");
        intro.setTextSize(14);
        intro.setTextColor(Color.rgb(70, 80, 95));
        intro.setPadding(0, dp(8), 0, dp(12));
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
        row.addView(bPing, blp);
        root.addView(row);
        bPing.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { pingBoard(); }
        });

        Button bNotif = mkBtn("① 授予「通知使用权」（读取高德/百度导航通知必需）", Color.rgb(44, 62, 90), 15);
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
                    Intent bi = new Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS, Uri.parse("package:" + getPackageName()));
                    startActivity(bi);
                } catch (Exception ignored) {}
            }
        });

        Button bStart = mkBtn("③ 开启桥接推送（然后去高德/百度开导航）", Color.rgb(26, 127, 75), 17);
        root.addView(bStart);
        bStart.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                startBridge();
            }
        });

        Button bStop = mkBtn("停止桥接并退出副屏", Color.rgb(176, 48, 44), 15);
        root.addView(bStop);
        bStop.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                Intent i = new Intent(MainActivity.this, BridgeService.class);
                stopService(i);
                NavStore.bridgeRunning = false;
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
            Toast.makeText(this, "提醒：尚未授予「通知使用权」，桥接会推 GPS/地图，但读不到高德转向文字", Toast.LENGTH_LONG).show();
        }
        Intent i = new Intent(this, BridgeService.class);
        i.putExtra(BridgeService.EXTRA_IP, ip);
        if (Build.VERSION.SDK_INT >= 26) startForegroundService(i); else startService(i);
        Toast.makeText(this, "桥接已启动！现在可以切到高德或百度地图开始导航", Toast.LENGTH_LONG).show();
    }

    private void pingBoard() {
        final String ip = ipInput.getText().toString().trim();
        NavStore.lastBoardPing = "测试中…";
        new Thread(new Runnable() {
            @Override public void run() {
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + ip + ":8080/ping").openConnection();
                    c.setConnectTimeout(4000);
                    c.setReadTimeout(4000);
                    int code = c.getResponseCode();
                    NavStore.lastBoardPing = code == 200 ? "连接成功（HTTP 200）" : "异常 HTTP " + code;
                } catch (Exception e) {
                    NavStore.lastBoardPing = "连接失败: " + e.getMessage() + "（确认手机与副屏同一 WiFi）";
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        }).start();
    }

    private void sendBoardStop() {
        final String ip = ipInput.getText().toString().trim();
        new Thread(new Runnable() {
            @Override public void run() {
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + ip + ":8080/").openConnection();
                    c.setRequestMethod("POST");
                    c.setConnectTimeout(3000);
                    c.setReadTimeout(3000);
                    c.setDoOutput(true);
                    c.getOutputStream().write("{\"stop\":true}".getBytes());
                    c.getResponseCode();
                } catch (Exception ignored) {
                } finally {
                    if (c != null) c.disconnect();
                }
            }
        }).start();
    }

    private void refreshStatus() {
        StringBuilder sb = new StringBuilder();
        sb.append("通知使用权：").append(isNotifAccessGranted() ? "已开启 ✓" : "未开启 ✗（读不到高德/百度导航文字）").append('\n');
        sb.append("定位权限：").append(checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED ? "已开启 ✓" : "未开启 ✗").append('\n');
        sb.append("桥接状态：").append(NavStore.bridgeRunning ? "运行中 ✓" : "未运行").append('\n');
        sb.append("副屏连接：").append(NavStore.lastBoardPing).append("\n\n");
        sb.append("【最近导航通知解析】\n").append(NavStore.lastNotifSummary).append("\n\n");
        sb.append("【手机 GPS】\n").append(NavStore.gpsText).append("\n\n");
        sb.append("【副屏推送统计】成功 ").append(NavStore.pushOk).append(" / 失败 ").append(NavStore.pushFail).append('\n');
        sb.append(NavStore.lastPushMsg);
        statusText.setText(sb.toString());
    }

    @Override
    protected void onResume() {
        super.onResume();
        uiHandler.removeCallbacks(statusTicker);
        uiHandler.post(statusTicker);
    }

    @Override
    protected void onPause() {
        uiHandler.removeCallbacks(statusTicker);
        super.onPause();
    }
}
