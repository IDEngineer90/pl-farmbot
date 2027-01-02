"""Strict NMEA parsing for the existing GNSS serial reader; no I/O."""
import math
import re

UTC = re.compile(r"[0-9]{6}(?:\.[0-9]+)?\Z")


def fields(sentence):
    if not isinstance(sentence,str) or not sentence.startswith("$") or "*" not in sentence:
        raise ValueError("missing NMEA checksum")
    payload, checksum = sentence[1:].rsplit("*",1)
    if len(checksum)!=2 or len(payload)>1024:
        raise ValueError("bad NMEA length")
    check=0
    for ch in payload:
        check ^= ord(ch)
    if check!=int(checksum,16):
        raise ValueError("NMEA checksum mismatch")
    return payload.split(",")


def epoch(text):
    if not UTC.fullmatch(text) or int(text[:2])>23 or int(text[2:4])>59 or int(text[4:6])>60:
        raise ValueError("invalid receiver epoch")
    # Normalize equivalent UTC spellings so duplicate sentences never
    # count as distinct fixes or extend freshness.
    return text.rstrip("0").rstrip(".") if "." in text else text


def newer_epoch(candidate, previous):
    if previous is None:
        return True
    def seconds(e):
        epoch(e)
        return int(e[:2])*3600+int(e[2:4])*60+float(e[4:])
    delta=(seconds(candidate)-seconds(previous))%86400
    return 0<delta<43200


def coordinate(raw, direction, latitude):
    if direction not in (("N","S") if latitude else ("E","W")):
        raise ValueError("invalid hemisphere")
    v=float(raw)
    if not math.isfinite(v) or v<0:
        raise ValueError("invalid position")
    deg=int(v//100)
    minutes=v-deg*100
    if not 0<=minutes<60:
        raise ValueError("invalid position minutes")
    decimal=deg+minutes/60
    if decimal>(90 if latitude else 180):
        raise ValueError("position out of range")
    return -decimal if direction in ("S","W") else decimal


def parse_gga(sentence):
    p=fields(sentence)
    if len(p)<10 or len(p[0])!=5 or not p[0].endswith("GGA"):
        raise ValueError("not GGA")
    e=epoch(p[1])
    quality=int(p[6])
    sats=int(p[7]) if p[7] else 0
    if quality==0:
        return {"epoch":e,"lat":None,"lon":None,"quality":0,"satellites":sats,"hdop":None}
    hdop=float(p[8])
    if not math.isfinite(hdop) or hdop<=0 or sats<0 or not 1<=quality<=9:
        raise ValueError("invalid fix quality fields")
    return {"epoch":e,"lat":coordinate(p[2],p[3],True),"lon":coordinate(p[4],p[5],False),
            "quality":quality,"satellites":sats,"hdop":hdop}


def parse_hpr(sentence):
    p=fields(sentence)
    if len(p)<7 or p[0]!="GNHPR":
        raise ValueError("not expected GNHPR format")
    e=epoch(p[1])
    q=int(p[5]) if p[5] else None
    sats=int(p[6]) if p[6] else None
    h=float(p[2]) if p[2] else None
    pitch=float(p[3]) if p[3] else None
    roll=float(p[4]) if p[4] else None
    if any(v is not None and not math.isfinite(v) for v in (h,pitch,roll)):
        raise ValueError("invalid heading")
    if h is not None and not 0<=h<=360:
        raise ValueError("heading out of range")
    return {"epoch":e,"heading":h,"pitch":pitch,"roll":roll,"quality":q,"satellites":sats}
