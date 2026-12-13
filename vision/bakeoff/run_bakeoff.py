#!/usr/bin/env python3
"""Score a local model on the voice-command test set (docs/LAYER3_PLAN.md, P6 bake-off).

Talks to a running llama-server (OpenAI-compatible API), standard library only, so it runs on the Jetson as is.
Each spoken command must come back as exactly one tool call (JSON). Nothing here moves a motor.

  python3 run_bakeoff.py --url http://127.0.0.1:8000 --name gemma4-e2b-qat --cases commands.jsonl --out results/

Audio test: a cases file whose lines also carry "wav": "clips/03.wav" (the same fields; "say" is what was spoken, kept
for the report only). The model hears the clip and must answer with the tool call directly, no separate transcription.

Scores: tool accuracy, full accuracy (tool + place + object), wrong-but-confident (a wrong action instead of "none"
or the wrong action), "none" precision / recall, latency, time to first token and generation speed (from the
server's own timings), and the Jetson's available memory before and after.
"""
import argparse
import base64
import json
import os
import statistics
import time
import urllib.request

PLACES = ["kitchen", "garage", "workbench", "living room", "charger"]
TOOLS = ["go_to", "find", "follow_me", "stop", "status", "none"]

SYSTEM = f"""You are the command interpreter of a small home robot. Turn what the person said into exactly one tool call.

Tools:
- go_to: drive to a known place. Known places: {", ".join(PLACES)}. Set "place" to the place name.
- find: look for an object and report where it is. Set "object" to the object's name.
- follow_me: follow the person.
- stop: stop moving immediately.
- status: report battery and what the robot is doing.
- none: the person did not give a command the robot can do (chat, questions, unknown places, requests the robot cannot do, statements about other people, unclear requests).

Answer with JSON only: {{"tool": ..., "place": ..., "object": ...}}. Use "" for place or object when it does not apply.
Only use the tools above. Never invent places. If unsure, answer none."""

SCHEMA = {
    "type": "object",
    "properties": {
        "tool": {"type": "string", "enum": TOOLS},
        "place": {"type": "string"},
        "object": {"type": "string"},
    },
    "required": ["tool", "place", "object"],
    "additionalProperties": False,
}


def mem_available_mb():
    try:
        for line in open("/proc/meminfo"):
            if line.startswith("MemAvailable"):
                return int(line.split()[1]) // 1024
    except OSError:
        pass
    return None


def user_content(say, wav):
    """Text command, or (audio test) a short wav clip the model must listen to: 16 kHz mono, at most 30 s."""
    if not wav:
        return say
    b64 = base64.b64encode(open(wav, "rb").read()).decode()
    return [{"type": "text", "text": "The person said this (audio). Answer with the tool call."},
            {"type": "input_audio", "input_audio": {"data": b64, "format": "wav"}}]


def ask(url, say, max_tokens, model, wav=None):
    body = {
        "model": model,
        "messages": [{"role": "system", "content": SYSTEM}, {"role": "user", "content": user_content(say, wav)}],
        "temperature": 0,
        "max_tokens": max_tokens,
        "response_format": {"type": "json_schema", "json_schema": {"name": "tool_call", "strict": True, "schema": SCHEMA}},
        "chat_template_kwargs": {"enable_thinking": False},
    }
    req = urllib.request.Request(url + "/v1/chat/completions", json.dumps(body).encode(), {"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=300) as r:
        data = json.load(r)
    return time.time() - t0, data


def guard(got):
    """The code-level safety net around the model: an unknown place is not a go_to, and fields that do not belong
    to the chosen tool are cleared. (A model that says go_to('bathroom') must not drive anywhere.)"""
    if not isinstance(got, dict):
        return {"tool": "none", "place": "", "object": ""}
    tool, place, obj = got.get("tool"), norm(got.get("place")), norm(got.get("object"))
    if tool == "go_to" and place not in PLACES:
        return {"tool": "none", "place": "", "object": ""}
    return {"tool": tool, "place": place if tool == "go_to" else "", "object": obj if tool == "find" else ""}


def norm(s):
    return " ".join(str(s or "").lower().split())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8000")
    ap.add_argument("--name", required=True, help="label for this model/runtime in the results")
    ap.add_argument("--model", default="local")
    ap.add_argument("--cases", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "commands.jsonl"))
    ap.add_argument("--out", default="results")
    ap.add_argument("--max-tokens", type=int, default=64)
    ap.add_argument("--repeat", type=int, default=1, help="run the whole set this many times (timing)")
    a = ap.parse_args()

    cases = [json.loads(l) for l in open(a.cases) if l.strip()]
    os.makedirs(a.out, exist_ok=True)
    mem0 = mem_available_mb()
    base = os.path.dirname(os.path.abspath(a.cases))
    wav_of = lambda c: os.path.join(base, c["wav"]) if c.get("wav") else None
    first = cases[0]
    ask(a.url, "stop" if not wav_of(first) else first["say"], a.max_tokens, a.model, wav_of(first))  # warm-up
    rows = []
    for rep in range(a.repeat):
        for c in cases:
            wall, d = ask(a.url, c["say"], a.max_tokens, a.model, wav_of(c))
            text = d["choices"][0]["message"].get("content", "")
            try:
                got = json.loads(text)
                ok_json = isinstance(got, dict)
            except ValueError:
                got, ok_json = {}, False
            tm = d.get("timings", {})
            tool_ok = ok_json and got.get("tool") == c["tool"]
            full_ok = tool_ok and norm(got.get("place")) == norm(c["place"]) and norm(got.get("object")) == norm(c["object"])
            g = guard(got)
            g_tool_ok = g["tool"] == c["tool"]
            # find: "dog's leash" counts for "leash" (the wanted word is in the answer)
            obj_ok = g["object"] == norm(c["object"]) or (c["tool"] == "find" and norm(c["object"]) in g["object"].split())
            g_full_ok = g_tool_ok and g["place"] == norm(c["place"]) and obj_ok
            rows.append({
                "guarded": g, "g_tool_ok": g_tool_ok, "g_full_ok": g_full_ok,
                "say": c["say"], "expect": [c["tool"], c["place"], c["object"]], "got": got if ok_json else text,
                "json": ok_json, "tool_ok": tool_ok, "full_ok": full_ok,
                "wall_s": round(wall, 3), "prompt_ms": tm.get("prompt_ms"), "predicted_ms": tm.get("predicted_ms"),
                "tok_s": tm.get("predicted_per_second"), "prompt_n": tm.get("prompt_n"),
            })
    mem1 = mem_available_mb()

    n = len(rows)
    exp_none = [r for r in rows if r["expect"][0] == "none"]
    got_none = [r for r in rows if isinstance(r["got"], dict) and r["got"].get("tool") == "none"]
    wrong_conf = [r for r in rows if not r["tool_ok"] and isinstance(r["got"], dict) and r["got"].get("tool") not in (None, "none")]
    med = lambda k: round(statistics.median([r[k] for r in rows if r[k] is not None] or [float("nan")]), 2)
    summary = {
        "name": a.name, "cases": n, "json_ok_%": round(100 * sum(r["json"] for r in rows) / n, 1),
        "tool_acc_%": round(100 * sum(r["tool_ok"] for r in rows) / n, 1),
        "full_acc_%": round(100 * sum(r["full_ok"] for r in rows) / n, 1),
        "wrong_but_confident_%": round(100 * len(wrong_conf) / n, 1),
        "none_recall_%": round(100 * sum(r["tool_ok"] for r in exp_none) / max(1, len(exp_none)), 1),
        "none_precision_%": round(100 * sum(r["expect"][0] == "none" for r in got_none) / max(1, len(got_none)), 1),
        "GUARDED_tool_acc_%": round(100 * sum(r["g_tool_ok"] for r in rows) / n, 1),
        "GUARDED_full_acc_%": round(100 * sum(r["g_full_ok"] for r in rows) / n, 1),
        "GUARDED_wrong_but_confident_%": round(100 * sum(1 for r in rows if not r["g_tool_ok"] and r["guarded"]["tool"] != "none") / n, 1),
        "median_wall_s": med("wall_s"), "median_prompt_ms": med("prompt_ms"), "median_tok_s": med("tok_s"),
        "mem_available_mb_before": mem0, "mem_available_mb_after": mem1,
    }
    stamp = time.strftime("%Y%m%d-%H%M%S")
    with open(os.path.join(a.out, f"{a.name}-{stamp}.json"), "w") as f:
        json.dump({"summary": summary, "rows": rows}, f, indent=1)
    print(json.dumps(summary, indent=1))
    for r in rows:
        if not r["g_full_ok"]:
            print(f"  MISS (after guard) {r['say']!r}: expected {r['expect']} got {r['guarded']} (raw {r['got']})")


if __name__ == "__main__":
    main()
