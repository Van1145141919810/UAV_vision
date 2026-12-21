# -*- coding: utf-8 -*-
"""TFmini 诊断记录 → flight 目录 tfmini_diag.jsonl。

背景（2026-12-17 flight_0048 → issue #39）：8 m 到顶后 TFmini 0.88 s 没有新样本，
但 height_control.jsonl 只记 clearance/stamp/age/reason，不记 strength/status，无法判断是
weak_signal / out_of_range / saturated。这里把 /diagnostics（节点 1 Hz 发布）写进 flight 日志，
并补记离地观测 valid/reason 的变化，覆盖落在两次 1 Hz 采样之间的短时异常。

记录内容（jsonl，每行一条，`kind` 区分）：
  header      表头
  diag        /diagnostics 快照：t, stamp, status, raw_distance_cm, strength, age_s,
              frames, valid_frames, checksum_errors, discarded_backlogs, mode
  obs_begin   离地观测从有效变为无效（异常开始）：t, reason, age_s, stamp, slant_m, clearance_m
  obs_reason  无效期间 reason 变化（如 stale_range → stale_attitude）
  obs_end     从无效恢复：同上 + duration_s（本次失效时长）
  summary     结束汇总：分状态计数 / 分 reason 计数 / 失效次数 / 总时长 / 最长一次

写入失败绝不影响飞行：所有函数吞掉异常；文件在 init() 只打开一次。记录失败只置 _ERR，
不抛异常、不阻塞控制环。
"""

import json
import os
import time

_FH = None
_ERR = None
_STATE = {}


def _reset():
    return {
        "diag": 0,
        "status_counts": {},
        "reason_counts": {},
        "invalid_episodes": 0,
        "invalid_total_s": 0.0,
        "longest_invalid_s": 0.0,
        "last_valid": None,
        "last_reason": None,
        "invalid_since": None,
    }


def error():
    """最近一次打开失败的原因；正常为 None。"""
    return _ERR


def init(path):
    """打开文件并写表头。失败只置 _ERR，不抛异常，返回是否成功。"""
    global _FH, _ERR, _STATE
    try:                              # 重复 init 时先关掉旧句柄
        if _FH is not None and not _FH.closed:
            _FH.close()
    except Exception:
        pass
    _STATE = _reset()
    _FH = None
    _ERR = None
    try:
        _FH = open(path, "w", encoding="utf-8")
        _write({"kind": "header", "t": round(time.time(), 3),
                "file": os.path.basename(path),
                "note": "diag=/diagnostics 1Hz(tfmini); obs_*=离地观测 valid/reason 变化(任务环每拍)"})
        return True
    except Exception as exc:          # 打不开日志不能影响飞行
        _ERR = str(exc)
        _FH = None
        return False


def _write(obj):
    if _FH is None:
        return
    try:
        if _FH.closed:
            return
        _FH.write(json.dumps(obj, ensure_ascii=False) + "\n")
        _FH.flush()
    except Exception:
        pass


def diag(record):
    """写一条 /diagnostics 快照（节点 1 Hz 发布）。"""
    try:
        rec = dict(record)
        rec["kind"] = "diag"
        _write(rec)
        _STATE["diag"] = _STATE.get("diag", 0) + 1
        status = rec.get("status")
        if status is not None:
            counts = _STATE.setdefault("status_counts", {})
            counts[str(status)] = counts.get(str(status), 0) + 1
    except Exception:
        pass


def _obs_record(kind, now, obs):
    return {
        "kind": kind,
        "t": round(float(now), 4),
        "valid": bool(getattr(obs, "valid", False)),
        "reason": getattr(obs, "reason", None),
        "age_s": getattr(obs, "age_s", None),
        "stamp": getattr(obs, "stamp_s", None),
        "slant_m": getattr(obs, "slant_m", None),
        "clearance_m": getattr(obs, "clearance_m", None),
    }


def observe(now, obs):
    """任务环每拍调用：记录离地观测 valid/reason 变化、失效段起止与分状态计数。

    0.23 s 的异常可能落在两次 1 Hz /diagnostics 之间 —— 这里按任务环（20 Hz）采样记录
    异常开始 / 恢复时间与持续时长，以及每个 reason 的计数。
    """
    try:
        valid = bool(getattr(obs, "valid", False))
        reason = getattr(obs, "reason", None)
        counts = _STATE.setdefault("reason_counts", {})
        key = str(reason)
        counts[key] = counts.get(key, 0) + 1
        now_f = float(now)

        prev_valid = _STATE.get("last_valid")
        prev_reason = _STATE.get("last_reason")
        if prev_valid is None:                       # 第一条：无效则算一次失效开始
            _STATE["last_valid"], _STATE["last_reason"] = valid, reason
            if not valid:
                _STATE["invalid_since"] = now_f
                _STATE["invalid_episodes"] = _STATE.get("invalid_episodes", 0) + 1
                _write(_obs_record("obs_begin", now, obs))
        elif valid == prev_valid and reason == prev_reason:
            pass
        else:
            _STATE["last_valid"], _STATE["last_reason"] = valid, reason
            if not valid:
                if prev_valid:
                    _STATE["invalid_since"] = now_f
                    _STATE["invalid_episodes"] = _STATE.get("invalid_episodes", 0) + 1
                    _write(_obs_record("obs_begin", now, obs))
                else:                                # 无效期内 reason 变化
                    _write(_obs_record("obs_reason", now, obs))
            else:
                started = _STATE.get("invalid_since")
                if started is not None:
                    # 失效时长从「最后一次有效观测」算到恢复（含阈值造成的检测滞后），更接近真实断流时长
                    base = _STATE.get("last_valid_t")
                    duration = max(0.0, now_f - (base if base is not None else started))
                    _STATE["invalid_total_s"] = _STATE.get("invalid_total_s", 0.0) + duration
                    _STATE["longest_invalid_s"] = max(_STATE.get("longest_invalid_s", 0.0), duration)
                    _STATE["invalid_since"] = None
                    rec = _obs_record("obs_end", now, obs)
                    rec["duration_s"] = round(duration, 3)
                    _write(rec)
        if valid:
            _STATE["last_valid_t"] = now_f           # 供下一次失效段计算时长
    except Exception:
        pass


def summary(now=None):
    """写一条汇总行（close 时调用）：分状态计数、分 reason 计数、失效次数/时长。"""
    try:
        rec = {
            "kind": "summary",
            "t": round(float(now if now is not None else time.time()), 3),
            "diag_records": _STATE.get("diag", 0),
            "status_counts": dict(_STATE.get("status_counts", {})),
            "obs_reason_counts": dict(_STATE.get("reason_counts", {})),
            "invalid_episodes": _STATE.get("invalid_episodes", 0),
            "invalid_total_s": round(_STATE.get("invalid_total_s", 0.0), 3),
            "longest_invalid_s": round(_STATE.get("longest_invalid_s", 0.0), 3),
            "open_invalid": _STATE.get("invalid_since") is not None,
        }
        _write(rec)
    except Exception:
        pass


def fsync():
    """随 fsync_all_logs 一起落盘；失败不影响飞行。"""
    try:
        if _FH is not None and not _FH.closed:
            _FH.flush()
            os.fsync(_FH.fileno())
    except Exception:
        pass


def close():
    """写 summary → flush → fsync → close。可重复调用。"""
    global _FH
    try:
        summary()
    except Exception:
        pass
    try:
        if _FH is not None and not _FH.closed:
            _FH.flush()
            try:
                os.fsync(_FH.fileno())
            except Exception:
                pass
            _FH.close()
    except Exception:
        pass
    _FH = None
