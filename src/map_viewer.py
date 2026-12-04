"""Live browser map viewer for the modular controller."""

import json
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


PAGE = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robotica map</title><style>
:root{color-scheme:dark;--bg:#111827;--panel:#1f2937;--ink:#e5e7eb;--muted:#9ca3af;--grid:#374151}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px system-ui,sans-serif}
header{padding:18px 22px 10px;display:flex;justify-content:space-between;align-items:end;gap:12px}h1{font-size:20px;margin:0}#status{color:var(--muted)}
main{padding:0 22px 24px;display:grid;grid-template-columns:minmax(0,1fr) 230px;gap:18px}.map-wrap{overflow:auto;background:#0b1220;border:1px solid var(--grid);border-radius:12px;padding:24px;min-height:450px}
.map{display:grid;gap:2px;justify-content:center;align-content:center}.tile{position:relative;min-width:72px;min-height:72px;border:2px solid #6b7280;border-radius:8px;display:flex;align-items:center;justify-content:center;font-weight:600;box-shadow:inset 0 0 0 1px #111827}.tile.current{outline:3px solid #facc15;z-index:2}.tile .coord{position:absolute;top:4px;left:6px;font-size:10px;color:#d1d5db;font-weight:400}.tile .mark{font-size:24px}.tile.floor{background:#d1d5db;color:#111827}.tile.start{background:#60a5fa;color:#07111f}.tile.hole{background:#111;color:#f87171}.tile.swamp{background:#a87945}.tile.contact\ tile{background:#22d3ee;color:#082f49}.tile.blue\ passage{background:#2563eb}.tile.purple\ passage{background:#8b5cf6}.tile.red\ passage{background:#ef4444}.tile.green\ passage{background:#22c55e;color:#052e16}.tile.yellow\ passage{background:#facc15;color:#422006}.tile.orange\ passage{background:#fb923c;color:#431407}.tile.unknown{background:#374151;color:#d1d5db}
.tile.wall-north{border-top-color:#030712}.tile.wall-east{border-right-color:#030712}.tile.wall-south{border-bottom-color:#030712}.tile.wall-west{border-left-color:#030712}.tile.hole-north,.tile.hole-east,.tile.hole-south,.tile.hole-west{border-color:#f87171}
aside{background:var(--panel);border-radius:12px;padding:16px;height:max-content}aside h2{font-size:15px;margin:0 0 10px}.legend{display:grid;grid-template-columns:16px 1fr;gap:8px 10px;align-items:center;color:var(--muted)}.swatch{width:16px;height:16px;border-radius:4px;border:1px solid #6b7280}.small{color:var(--muted);line-height:1.45;margin-top:16px}@media(max-width:760px){main{grid-template-columns:1fr}header{align-items:start;flex-direction:column}.tile{min-width:58px;min-height:58px}}
</style></head><body><header><h1>Robotica2-67- · mappa live</h1><div id="status">in attesa dei dati…</div></header><main><section class="map-wrap"><div id="map" class="map" role="img" aria-label="Mappa delle tile esplorate"></div></section><aside><h2>Legenda</h2><div class="legend"><i class="swatch" style="background:#60a5fa"></i><span>Start</span><i class="swatch" style="background:#d1d5db"></i><span>Pavimento</span><i class="swatch" style="background:#111"></i><span>Buco / non attraversare</span><i class="swatch" style="background:#a87945"></i><span>Palude</span><i class="swatch" style="background:#22d3ee"></i><span>Contatto</span><i class="swatch" style="background:#374151"></i><span>Non ancora osservata</span></div><p class="small">Bordo scuro = parete osservata. Bordo rosso = buco. Bordo giallo = robot.</p></aside></main>
<script>
const map=document.getElementById('map'),status=document.getElementById('status');
function esc(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function draw(data){const tiles=data.tiles||[];if(!tiles.length){status.textContent='in attesa dei dati…';return}const xs=tiles.map(t=>t.x),ys=tiles.map(t=>t.y),minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys);map.style.gridTemplateColumns=`repeat(${maxX-minX+1},minmax(58px,72px))`;const by=new Map(tiles.map(t=>[`${t.x},${t.y}`,t]));map.innerHTML='';for(let y=maxY;y>=minY;y--)for(let x=minX;x<=maxX;x++){const t=by.get(`${x},${y}`)||{x,y,terrain:'unknown',edges:{}};const e=t.edges||{};const cl=['tile',t.terrain||'unknown',t.current?'current':'',...['north','east','south','west'].filter(d=>e[d]==='wall').map(d=>'wall-'+d),...['north','east','south','west'].filter(d=>e[d]==='hole').map(d=>'hole-'+d)].join(' ');const mark=t.current?'🤖':(t.terrain==='hole'?'⬛':(t.terrain==='start'?'S':''));map.insertAdjacentHTML('beforeend',`<div class="${cl}" title="tile (${x}, ${y}) · ${esc(t.terrain||'unknown')}"><span class="coord">${x},${y}</span><span class="mark">${mark}</span></div>`)}status.textContent=`${tiles.length} tile · ultimo aggiornamento ${new Date().toLocaleTimeString()}`}
async function refresh(){try{const r=await fetch('/state.json?'+Date.now());draw(await r.json())}catch(e){status.textContent='controller non connesso'}setTimeout(refresh,250)}refresh();
</script></body></html>'''


class Handler(BaseHTTPRequestHandler):
    state_path = Path("live_map.json")

    def do_GET(self):
        if self.path.split("?", 1)[0] == "/state.json":
            try:
                payload = self.state_path.read_text(encoding="utf-8")
            except OSError:
                payload = json.dumps({"tiles": []})
            body = payload.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
        else:
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        return


def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("live_map.json")
    Handler.state_path = path.resolve()
    server = ThreadingHTTPServer(("127.0.0.1", 8765), Handler)
    url = "http://127.0.0.1:8765/"
    print("Map viewer: %s" % url)
    threading.Timer(0.25, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.shutdown()


if __name__ == "__main__":
    main()
