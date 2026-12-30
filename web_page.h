/*========================================================================
 * web_page.h - 手机监控网页模板 (仅由 monitor.cpp 包含)
 *   __SSE_PORT__ 会在发送前由 monitor.cpp 替换为 SSE_PORT 宏的值
 *========================================================================*/
#ifndef WEB_PAGE_H
#define WEB_PAGE_H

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
#log{height:230px;overflow-y:auto;background:#0a0f16;border:1px solid #263241;border-radius:6px;padding:8px;font:12px/1.45 Consolas,Monaco,monospace;white-space:pre-wrap;word-break:break-all}
#log div{border-bottom:1px solid #16202b;padding:2px 0}
.t{color:#64748b}
.tip{font-size:12px;color:#8b9bb0;margin-top:8px}
</style>
</head>
<body>
<h1>遥控车缓启动控制器</h1>
<div class="sub">ESP32-C3 &nbsp;|&nbsp; AP: RC-CAR-SOFTSTART &nbsp;|&nbsp; <span id="ip"></span> &nbsp;|&nbsp; 在线 <span id="uptime">0s</span></div>

<div class="card">
<h2>实时运行状态</h2>
<div class="grid">
<div class="item"><div class="k">方向 / 状态</div><div class="v"><span class="badge" id="dir">-</span> <span class="badge" id="state">-</span></div></div>
<div class="item"><div class="k">输出占空比</div><div class="v" id="duty">0.00%</div></div>
<div class="item"><div class="k">目标占空比</div><div class="v" id="target">0.00%</div></div>
<div class="item"><div class="k">电池电压</div><div class="v" id="batt">- V</div></div>
<div class="item"><div class="k">M+ / M- ADC</div><div class="v" id="adc">- / -</div></div>
<div class="item"><div class="k">松手电平 REL</div><div class="v" id="rel">-</div></div>
<div class="item"><div class="k">IS 电流 ADC</div><div class="v" id="is">-</div></div>
<div class="item"><div class="k">客户端 / 空闲内存</div><div class="v" id="mem">- / -</div></div>
</div>
<div class="tip" id="relhint">REL 接近 0 表示原车松手为 0/0；接近满码 1354 表示 12/12</div>
</div>

<div class="card">
<h2>运行参数 (保存到 Flash NVS)</h2>
<div class="row">
<div><label>缓加速时间 ms (起步)</label><input id="accel_ms" type="number" min="100" max="10000"></div>
<div><label>缓减速时间 ms (松手)</label><input id="decel_ms" type="number" min="100" max="10000"></div>
<div><label>换向归零时间 ms</label><input id="rev_decel_ms" type="number" min="50" max="5000"></div>
<div><label>换向等待时间 ms</label><input id="rev_wait_ms" type="number" min="50" max="5000"></div>
<div><label>最大占空比 %</label><input id="duty_limit_pct" type="number" min="1" max="100"></div>
<div><label>松手对称判据 ADC 码</label><input id="symmetry_diff" type="number" min="1" max="500"></div>
<div><label>过流保护 0=关 1=开</label><input id="current_protect" type="number" min="0" max="1"></div>
<div><label>过流阈值 IS ADC 码</label><input id="is_overload_code" type="number" min="1" max="4095"></div>
</div>
<button id="btn_save">保存参数并生效</button>
<div class="row">
<button id="btn_reset" class="sec">恢复默认参数</button>
<button id="btn_ota" class="warn">进入 OTA 升级模式</button>
</div>
</div>

<div class="card">
<h2>实时日志</h2>
<div id="log"></div>
<div class="tip">日志同时输出到板子 USB 串口 115200；OTA 上传 .bin 后自动重启生效</div>
</div>

<script>
var lastSeq = 0;
var el = function(id){ return document.getElementById(id); };
el('ip').textContent = location.host;

function fmtTime(ms){
  var s = Math.floor(ms/1000);
  if (s < 60) return s + 's';
  var m = Math.floor(s/60);
  if (m < 60) return m + 'm' + (s%60) + 's';
  return Math.floor(m/60) + 'h' + (m%60) + 'm';
}

function addLog(text){
  var parts = text.split('|');
  var ts = parts[0];
  var msg = parts.slice(1).join('|');
  var d = document.createElement('div');
  var t = document.createElement('span');
  t.className = 't';
  t.textContent = '[' + fmtTime(Number(ts) || 0) + '] ';
  d.appendChild(t);
  d.appendChild(document.createTextNode(msg));
  var box = el('log');
  box.appendChild(d);
  while (box.childNodes.length > 120) box.removeChild(box.firstChild);
  box.scrollTop = box.scrollHeight;
}

function applyCfg(c){
  el('accel_ms').value = c.accel_ms;
  el('decel_ms').value = c.decel_ms;
  el('rev_decel_ms').value = c.rev_decel_ms;
  el('rev_wait_ms').value = c.rev_wait_ms;
  el('duty_limit_pct').value = Math.round(c.duty_limit / 100);
  el('symmetry_diff').value = c.symmetry_diff;
  el('current_protect').value = c.current_protect;
  el('is_overload_code').value = c.is_overload_code;
}

function connect(){
  var es = new EventSource('http://' + location.hostname + ':__SSE_PORT__/?last=' + lastSeq);
  es.addEventListener('status', function(e){
    var s = JSON.parse(e.data);
    el('uptime').textContent = fmtTime(s.run_ms);
    el('dir').textContent = s.dir_name;
    el('state').textContent = s.state_name;
    el('duty').textContent = s.duty.toFixed(2) + '%';
    el('target').textContent = s.target.toFixed(2) + '%';
    el('batt').textContent = (s.batt_mv / 1000).toFixed(2) + ' V';
    el('adc').textContent = s.adc_fwd + ' / ' + s.adc_rev;
    el('rel').textContent = s.rel;
    el('is').textContent = s.is;
    el('mem').textContent = s.clients + ' / ' + Math.round(s.heap/1024) + ' KB';
  });
  es.addEventListener('log', function(e){
    lastSeq = Number(e.lastEventId);
    addLog(e.data);
  });
}

function loadCfg(){
  fetch('/api/config').then(function(r){ return r.json(); }).then(applyCfg);
}

loadCfg();
connect();

el('btn_save').onclick = function(){
  var c = {
    accel_ms: Number(el('accel_ms').value),
    decel_ms: Number(el('decel_ms').value),
    rev_decel_ms: Number(el('rev_decel_ms').value),
    rev_wait_ms: Number(el('rev_wait_ms').value),
    duty_limit: Number(el('duty_limit_pct').value) * 100,
    symmetry_diff: Number(el('symmetry_diff').value),
    current_protect: Number(el('current_protect').value),
    is_overload_code: Number(el('is_overload_code').value)
  };
  fetch('/api/config', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(c)})
    .then(function(r){ return r.text(); })
    .then(function(t){ alert(t); });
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
</script>
</body>
</html>
)rawliteral";

#endif
