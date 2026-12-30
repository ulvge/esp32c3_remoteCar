/*========================================================================
 * web_page.h - 手机监控网页模板 (仅由 monitor.cpp 包含)
 *   __SSE_PORT__ / __GEAR_COUNT__ / __AP_SSID__ / __FW_VERSION__ / __FW_BUILD__
 *   会在发送前由 monitor.cpp 替换为对应宏的值
 *========================================================================*/
#ifndef WEB_PAGE_H
#define WEB_PAGE_H

static const char LOGIN_PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>遥控车控制器 · 访问验证</title>
<style>
*{box-sizing:border-box}
body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;background:#0f141b;color:#e6edf5;font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:16px}
.card{width:100%;max-width:340px;background:#18202a;border:1px solid #2a3645;border-radius:12px;padding:20px}
h1{font-size:17px;margin:0 0 4px;color:#4fc3f7}
.sub{color:#8b9bb0;font-size:12px;margin-bottom:16px}
.tip{color:#f59e0b;font-size:12px;min-height:20px;margin-bottom:10px}
input{width:100%;background:#0f1620;border:1px solid #344254;border-radius:6px;color:#e6edf5;padding:10px;font-size:16px}
button{width:100%;background:#1d6fbd;color:#fff;border:0;border-radius:6px;padding:10px;font-size:15px;cursor:pointer;margin-top:14px}
</style>
</head>
<body>
<div class="card">
<h1>遥控车缓启动控制器</h1>
<div class="sub">ESP32-C3 &nbsp;|&nbsp; 访问受密码保护</div>
<div class="tip" id="tip">__LOGIN_TIP__</div>
<form method="post" action="/api/login">
<input id="pwd" name="password" type="password" inputmode="numeric" autocomplete="current-password" placeholder="请输入访问密码" autofocus>
<button type="submit">解锁</button>
</form>
</div>
</body>
</html>
)rawliteral";

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>遥控车缓启动控制器 ESP32-C3</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0f141b;color:#e6edf5;font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:14px}
h1{font-size:18px;margin:0 0 4px;color:#4fc3f7}
.sub{color:#8b9bb0;font-size:12px;margin-bottom:14px}
.card{background:#18202a;border:1px solid #2a3645;border-radius:10px;padding:12px;margin-bottom:12px}
.card h2{font-size:14px;margin:0 0 10px;color:#7dd3fc;border-bottom:1px solid #2a3645;padding-bottom:6px}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}
.item{background:#111824;border-radius:6px;padding:7px 9px}
.k{color:#8b9bb0;font-size:11px}
.v{font-size:16px;font-weight:600;color:#f0f6fc;word-break:break-all}
.badge{display:inline-block;padding:1px 7px;border-radius:4px;background:#1e3a5f;color:#7dd3fc;font-size:12px}
label{display:block;font-size:12px;color:#9fb0c4;margin-top:8px}
input{width:100%;background:#0f1620;border:1px solid #344254;border-radius:5px;color:#e6edf5;padding:6px 8px;font-size:14px}
.row{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
button{background:#1d6fbd;color:#fff;border:0;border-radius:6px;padding:9px 12px;font-size:14px;cursor:pointer;margin-top:12px;width:100%}
button:hover{background:#2680d6}
button.sec{background:#334155}
button.warn{background:#b45309}
.tabs{display:flex;gap:8px;margin-bottom:12px}
.tabs button{flex:1;margin-top:0;background:#1e293b;color:#9fb0c4;border:1px solid #2a3645;border-radius:8px;padding:10px}
.tabs button.active{background:#1d6fbd;color:#fff;border-color:#2680d6}
.logbar{display:flex;justify-content:space-between;font-size:11px;color:#8b9bb0;margin-bottom:8px}
#log{height:calc(100vh - 210px);min-height:320px;overflow-y:auto;background:#0a0f16;border:1px solid #263241;border-radius:6px;padding:8px;font:12px/1.45 Consolas,Monaco,monospace;white-space:pre-wrap;word-break:break-all}
#log div{border-bottom:1px solid #16202b;padding:2px 0}
.t{color:#64748b}
.tip{font-size:12px;color:#8b9bb0;margin-top:8px}
.bar{height:8px;background:#0a0f16;border-radius:4px;margin-top:6px;overflow:hidden}
.bar>i{display:block;height:100%;width:0;background:linear-gradient(90deg,#f59e0b,#22c55e);transition:width .3s}
</style>
</head>
<body>
<h1>遥控车缓启动控制器</h1>
<div class="sub">ESP32-C3 &nbsp;|&nbsp; v__FW_VERSION__ (__FW_BUILD__) &nbsp;|&nbsp; AP: __AP_SSID__ &nbsp;|&nbsp; <span id="ip"></span> &nbsp;|&nbsp; 在线 <span id="uptime">0s</span></div>

<div class="tabs">
<button id="tab_main" class="tab active" type="button">监控 / 参数</button>
<button id="tab_log" class="tab" type="button">实时日志</button>
</div>

<div id="pane_main">
<div class="card">
<h2>实时运行状态</h2>
<div class="grid">
<div class="item"><div class="k">方向 / 状态</div><div class="v"><span class="badge" id="dir">-</span> <span class="badge" id="state">-</span></div></div>
<div class="item"><div class="k">估算电量 (4S 铁锂)</div><div class="v" id="soc">- %</div><div class="bar"><i id="socbar"></i></div></div>
<div class="item"><div class="k">输出占空比</div><div class="v" id="duty">0.00%</div></div>
<div class="item"><div class="k">目标占空比</div><div class="v" id="target">0.00%</div></div>
<div class="item"><div class="k">遥控档位 / 源占空比</div><div class="v" id="gear">-</div></div>
<div class="item"><div class="k">生效加速 / 松手减速</div><div class="v" id="ramp">- / - ms</div></div>
<div class="item"><div class="k">电池端电压 / 估算 OCV</div><div class="v" id="batt">- / - V</div></div>
<div class="item"><div class="k">电池状态 / 静置计时</div><div class="v" id="batt_state">-</div></div>
<div class="item"><div class="k">压降补偿 / 估算电流</div><div class="v" id="sag">-</div></div>
<div class="item"><div class="k">M+ / M- 滤波电压</div><div class="v" id="adc">- / -</div></div>
<div class="item"><div class="k">松手电平 REL</div><div class="v" id="rel">-</div></div>
<div class="item"><div class="k">IS 滤波电压</div><div class="v" id="is">-</div></div>
<div class="item"><div class="k">反向急减速中</div><div class="v" id="brake">-</div></div>
<div class="item"><div class="k">摇摇车模式 / 周期</div><div class="v" id="rock">-</div></div>
<div class="item"><div class="k">客户端 / 空闲内存</div><div class="v" id="mem">- / -</div></div>
</div>
<div class="tip" id="relhint">REL 接近 0 表示原车松手为 0/0；接近当前电池端电压表示 12/12。电量按静置 OCV + 带载压降补偿估算，静置 5 秒后最准</div>
</div>

<div class="card">
<h2>运行参数 (保存到 Flash NVS)</h2>
<div class="row">
<div><label>缓加速时间 ms (起步)</label><input id="accel_ms" type="number" min="100" max="10000"></div>
<div><label>缓减速时间 ms (松手)</label><input id="decel_ms" type="number" min="100" max="10000"></div>
<div><label>反向急减速归零 ms (前进中按后退)</label><input id="brake_decel_ms" type="number" min="50" max="5000"></div>
<div><label>归零后换向等待 ms (安全下限 200)</label><input id="rev_wait_ms" type="number" min="200" max="5000"></div>
<div><label>最大占空比 %</label><input id="duty_limit_pct" type="number" min="1" max="100"></div>
<div><label>松手对称判据 mV</label><input id="symmetry_diff_mv" type="number" min="10" max="4000"></div>
<div><label>点动缓上升 ms (0→最高速)</label><input id="jog_up_ms" type="number" min="100" max="3000"></div>
<div><label>点动缓下降 ms (最高速→0)</label><input id="jog_down_ms" type="number" min="100" max="3000"></div>
<div><label>点动最高占空比 % (固定低速上限)</label><input id="jog_duty_max_pct" type="number" min="5" max="50"></div>
<div><label>摇摇车模式 0=关 1=开</label><input id="rock_enable" type="number" min="0" max="1"></div>
<div><label>摇摇车最高占空比 % (UI 可调并持久化)</label><input id="rock_duty_limit_pct" type="number" min="5" max="100"></div>
<div><label>摇摇车加速时间 ms</label><input id="rock_accel_ms" type="number" min="100" max="3000"></div>
<div><label>摇摇车减速时间 ms</label><input id="rock_decel_ms" type="number" min="100" max="3000"></div>
<div><label>过流保护 0=关 1=开</label><input id="current_protect" type="number" min="0" max="1"></div>
<div><label>过流阈值 IS 电压 mV</label><input id="is_overload_mv" type="number" min="1" max="30000"></div>
</div>
<button id="btn_save">保存参数并生效</button>
<button id="btn_gear_learn" class="sec">学习遥控档位 (依次按住每个档位 ≥0.5s，共 __GEAR_COUNT__ 档)</button>
<div class="row">
<button id="btn_reset" class="sec">恢复默认参数</button>
<button id="btn_ota" class="warn">进入 OTA 升级模式</button>
</div>
<button id="btn_reboot" class="sec">重启设备 (需输入密码验证)</button>
<div class="tip" id="learnhint">档位学习状态：待机</div>
</div>
</div>

<div id="pane_log" style="display:none">
<div class="card">
<h2>实时日志</h2>
<div class="logbar"><span id="time_src">时间来源：相对毫秒 (等待同步)</span><span>已显示 <span id="log_count">0</span> 条</span></div>
<div id="log"></div>
<div class="tip">日志经 SSE 实时推送，断线与重连按序号补发历史；同条日志也输出到 USB 串口 115200，时间戳一致</div>
</div>
</div>

<script>
var lastSeq = 0;
var s_timeSynced = false;
var timeFromPhone = false;
var el = function(id){ return document.getElementById(id); };

function updateTimeSrc(){
  if (timeFromPhone){
    el('time_src').textContent = '时间来源：手机真实时钟 (已同步)';
  } else if (s_timeSynced){
    el('time_src').textContent = '时间来源：内部 RTC 恢复 (重启不丢)';
  } else {
    el('time_src').textContent = '时间来源：相对毫秒 (未同步)';
  }
}
el('ip').textContent = location.host;

function fmtTime(ms){
  var s = Math.floor(ms/1000);
  if (s < 60) return s + 's';
  var m = Math.floor(s/60);
  if (m < 60) return m + 'm' + (s%60) + 's';
  return Math.floor(m/60) + 'h' + (m%60) + 'm';
}

function switchTab(name){
  var box;
  if (name === 'log'){
    el('pane_main').style.display = 'none';
    el('pane_log').style.display = '';
    el('tab_main').className = 'tab';
    el('tab_log').className = 'tab active';
    box = el('log');
    box.scrollTop = box.scrollHeight;
  } else {
    el('pane_main').style.display = '';
    el('pane_log').style.display = 'none';
    el('tab_main').className = 'tab active';
    el('tab_log').className = 'tab';
  }
}

function pad2(n){
  if (n < 10) return '0' + n;
  return '' + n;
}
function pad3(n){
  var s = '00' + n;
  return s.slice(-3);
}

function fmtStamp(stamp, synced){
  var d, ms, s, m;
  if (synced){
    d = new Date(stamp);
    return pad2(d.getHours()) + ':' + pad2(d.getMinutes()) + ':' + pad2(d.getSeconds()) + '.' + pad3(d.getMilliseconds());
  }
  ms = Math.floor(stamp) || 0;
  s = Math.floor(ms / 1000);
  m = Math.floor(s / 60);
  return pad2(m % 60) + ':' + pad2(s % 60) + '.' + pad3(ms % 1000);
}

function addLog(text){
  var parts = text.split('|');
  var stamp = Number(parts[0]) || 0;
  var synced = Number(parts[1]) === 1;
  var msg = parts.slice(2).join('|');
  var d = document.createElement('div');
  var t = document.createElement('span');
  t.className = 't';
  t.textContent = '[' + fmtStamp(stamp, synced) + '] ';
  d.appendChild(t);
  d.appendChild(document.createTextNode(msg));
  var box = el('log');
  box.appendChild(d);
  while (box.childNodes.length > 400) box.removeChild(box.firstChild);
  box.scrollTop = box.scrollHeight;
  el('log_count').textContent = String(box.childNodes.length);
}

function syncTime(){
  fetch('/api/time', {method:'POST', body:String(Date.now())}).then(function(r){
    if (r.ok){
      timeFromPhone = true;
      updateTimeSrc();
    }
  });
}

function applyCfg(c){
  el('accel_ms').value = c.accel_ms;
  el('decel_ms').value = c.decel_ms;
  el('brake_decel_ms').value = c.brake_decel_ms;
  el('rev_wait_ms').value = c.rev_wait_ms;
  el('duty_limit_pct').value = Math.round(c.duty_limit / 100);
  el('symmetry_diff_mv').value = c.symmetry_diff_mv;
  el('jog_up_ms').value = c.jog_up_ms;
  el('jog_down_ms').value = c.jog_down_ms;
  el('jog_duty_max_pct').value = Math.round(c.jog_duty_max / 100);
  el('rock_enable').value = c.rock_enable;
  el('rock_duty_limit_pct').value = Math.round(c.rock_duty_limit / 100);
  el('rock_accel_ms').value = c.rock_accel_ms;
  el('rock_decel_ms').value = c.rock_decel_ms;
  el('current_protect').value = c.current_protect;
  el('is_overload_mv').value = c.is_overload_mv;
}

function connect(){
  fetch('/api/auth_token').then(function(r){
    if (!r.ok){
      location.reload();
      return '';
    }
    return r.text();
  }).then(function(token){
    if (token){
      startSse(token);
    }
  });
}

function startSse(token){
  var es = new EventSource('http://' + location.hostname + ':__SSE_PORT__/?token=' + token + '&last=' + lastSeq);
  es.addEventListener('status', function(e){
    var s = JSON.parse(e.data);
    el('uptime').textContent = fmtTime(s.run_ms);
    el('dir').textContent = s.dir_name;
    el('state').textContent = s.state_name;
    el('duty').textContent = s.duty.toFixed(2) + '%';
    el('target').textContent = s.target.toFixed(2) + '%';
    el('soc').textContent = s.soc.toFixed(1) + ' %';
    el('socbar').style.width = Math.max(0, Math.min(100, s.soc)) + '%';
    el('gear').textContent = s.gear_name + '档 / 源 ' + s.src_duty.toFixed(0) + '%';
    el('ramp').textContent = s.gear_accel_ms + ' / ' + s.gear_decel_ms + ' ms';
    el('batt').textContent = (s.batt_mv / 1000).toFixed(2) + ' / ' + (s.ocv_mv / 1000).toFixed(2) + ' V';
    if (s.batt_charging){
      el('batt_state').textContent = '充电中';
    } else if (s.batt_loaded){
      el('batt_state').textContent = '带载 (压降补偿中)';
    } else {
      el('batt_state').textContent = '静置 ' + (s.rest_ms / 1000).toFixed(1) + 's';
    }
    el('sag').textContent = s.sag_mv + ' mV / ' + Math.round(s.cur_ma) + ' mA';
    el('adc').textContent = s.adc_fwd_mv + ' / ' + s.adc_rev_mv + ' mV';
    el('rel').textContent = s.rel + ' mV';
    el('is').textContent = s.is_mv + ' mV';
    if (s.brake_req){
      el('brake').textContent = '是 (急减速)';
    } else {
      el('brake').textContent = '否';
    }
    if (s.rock_active){
      el('rock').textContent = '已识别 / ' + s.rock_period_ms + ' ms (半周期 ' + s.rock_half_ms + ' ms, 上限 ' + Math.round(s.rock_limit / 100) + '%)';
    } else {
      el('rock').textContent = '未识别';
    }
    if (s.gear_learn_active){
      el('learnhint').textContent = '档位学习中：已采集 ' + s.gear_learn_count + ' / __GEAR_COUNT__ 档';
    } else {
      el('learnhint').textContent = '档位学习状态：已完成，阈值已保存到 Flash NVS';
    }
    el('mem').textContent = s.clients + ' / ' + Math.round(s.heap/1024) + ' KB';
    s_timeSynced = (s.time_synced === 1);
    updateTimeSrc();
  });
  es.addEventListener('log', function(e){
    lastSeq = Number(e.lastEventId);
    addLog(e.data);
  });
  es.onerror = function(){
    if (es.readyState === EventSource.CLOSED){
      location.reload();
    }
  };
}

function loadCfg(){
  fetch('/api/config').then(function(r){ return r.json(); }).then(applyCfg);
}

el('tab_main').onclick = function(){ switchTab('main'); };
el('tab_log').onclick = function(){ switchTab('log'); };

loadCfg();
syncTime();
connect();

el('btn_save').onclick = function(){
  var c = {
    accel_ms: Number(el('accel_ms').value),
    decel_ms: Number(el('decel_ms').value),
    brake_decel_ms: Number(el('brake_decel_ms').value),
    rev_wait_ms: Number(el('rev_wait_ms').value),
    duty_limit: Number(el('duty_limit_pct').value) * 100,
    symmetry_diff_mv: Number(el('symmetry_diff_mv').value),
    jog_up_ms: Number(el('jog_up_ms').value),
    jog_down_ms: Number(el('jog_down_ms').value),
    jog_duty_max: Number(el('jog_duty_max_pct').value) * 100,
    rock_enable: Number(el('rock_enable').value),
    rock_duty_limit: Number(el('rock_duty_limit_pct').value) * 100,
    rock_accel_ms: Number(el('rock_accel_ms').value),
    rock_decel_ms: Number(el('rock_decel_ms').value),
    current_protect: Number(el('current_protect').value),
    is_overload_mv: Number(el('is_overload_mv').value)
  };
  fetch('/api/config', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(c)})
    .then(function(r){ return r.text(); })
    .then(function(t){ alert(t); });
};

el('btn_gear_learn').onclick = function(){
  if (!confirm('开始学习档位？请依次按住每个档位至少 0.5 秒，顺序不限。')) return;
  fetch('/api/gear_learn', {method:'POST'}).then(function(r){ return r.text(); }).then(function(t){ alert(t); });
};

el('btn_reset').onclick = function(){
  if (!confirm('确定恢复默认参数？')) return;
  fetch('/api/reset').then(function(r){ return r.text(); }).then(function(t){
    loadCfg();
    alert(t);
  });
};

el('btn_ota').onclick = function(){
  if (!confirm('进入升级模式后电机将停机。确定继续？')) return;
  fetch('/api/ota', {method:'POST'}).then(function(r){ return r.text(); }).then(function(){
    location.href = '/update';
  });
};

el('btn_reboot').onclick = function(){
  var pwd = prompt('请输入访问密码以确认重启设备：');
  if (pwd === null) return;
  fetch('/api/reboot', {method:'POST', body:pwd}).then(function(r){
    return r.text().then(function(t){ return {ok:r.ok, text:t}; });
  }).then(function(res){
    alert(res.text);
    if (res.ok){
      setTimeout(function(){ location.reload(); }, 1500);
    }
  });
};
</script>
</body>
</html>
)rawliteral";

#endif
