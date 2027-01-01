#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 RogerBytes
# SPDX-License-Identifier: GPL-3.0+
"""The bench's hooks in PCSX2's own files (the BOZO_BENCH(...) lines, their #includes, the few lines changed), put back
on a new PCSX2 release by their landmarks rather than by line numbers: each one is placed after the PCSX2 lines it
followed (found by their text, wherever they are now, blank lines and indentation not counted), so code moved around
or reformatted does not stop it. A hook whose landmark is gone is reported; nothing is guessed.

  apply_hooks.py make BASE     hooks.json written from this tree's changes to PCSX2's files since BASE (a git ref)
  apply_hooks.py apply         the hooks put into this tree (a clean PCSX2 of another version, pcsx2/Bench copied in)
  apply_hooks.py check BASE    BASE's files with the hooks applied must be this tree's files exactly (CI, on master)

Exit status: 0 done, 1 some hook not placed (their list printed), 2 usage."""
import difflib
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
MANIFEST = os.path.join(HERE, 'hooks.json')
MAX_CONTEXT = 6  # landmark lines at most before a hook, fewer when they are enough to find one place


def git(*args):
    return subprocess.run(['git', '-C', ROOT, *args], check=True, capture_output=True, text=True).stdout


def changed_files(base):
    out = git('diff', '--name-only', base, '--', 'pcsx2', ':!pcsx2/Bench')
    return [f for f in out.splitlines() if f]


def key(line):
    return line.strip()


def matches(lines, context, end):
    """Whether the non-blank lines ending at index end (inclusive) are context (compared by their text)."""
    i = end
    for want in reversed(context):
        while i >= 0 and not key(lines[i]):
            i -= 1
        if i < 0 or key(lines[i]) != want:
            return False
        i -= 1
    return True


def find(lines, context):
    return [i for i in range(len(lines)) if key(lines[i]) and matches(lines, context, i)]


def landmark(lines, at):
    """The shortest run of non-blank lines ending at index `at` found at one place only (or the longest one tried), and
    which of its places this is."""
    prev = [i for i in range(at, -1, -1) if key(lines[i])]
    context = []
    for n in range(1, MAX_CONTEXT + 1):
        if n > len(prev):
            break
        context = [key(lines[i]) for i in reversed(prev[:n])]
        places = find(lines, context)
        if len(places) == 1:
            return context, 0
    places = find(lines, context)
    return context, places.index(prev[0]) if prev else 0


def make(base):
    hooks = []
    for path in changed_files(base):
        old = git('show', f'{base}:{path}').splitlines()
        new = open(os.path.join(ROOT, path), encoding='utf-8').read().splitlines()
        for tag, i1, i2, j1, j2 in difflib.SequenceMatcher(None, old, new, autojunk=False).get_opcodes():
            if tag == 'equal':
                continue
            if tag == 'delete':
                raise SystemExit(f'{path}: lines removed from PCSX2 ({old[i1:i2]}): not a hook, change it into one')
            entry = {'file': path, 'lines': new[j1:j2]}
            if tag == 'replace':
                # a PCSX2 line changed: the lines it was, found by their own text
                entry['replaces'] = [key(l) for l in old[i1:i2]]
                entry['after'], entry['nth'] = landmark(old, i1 - 1) if i1 else ([], 0)
            else:
                if i1 == 0:
                    entry['after'], entry['nth'] = [], 0
                else:
                    entry['after'], entry['nth'] = landmark(old, i1 - 1)
                # blank lines of PCSX2 between the landmark and the hook, kept before it
                k = i1 - 1
                gap = 0
                while k >= 0 and not key(old[k]):
                    gap += 1
                    k -= 1
                entry['gap'] = gap
            hooks.append(entry)
    with open(MANIFEST, 'w', encoding='utf-8') as f:
        json.dump(hooks, f, indent=1)
        f.write('\n')
    print(f'{len(hooks)} hook(s) in {len(set(h["file"] for h in hooks))} file(s): {MANIFEST}')


def candidates(lines, h):
    """The places of the hook's landmark: its whole landmark first; if PCSX2 changed some of those lines, the shorter
    ones nearest the hook, taken only where they are found at one place."""
    ctx = h['after']
    places = find(lines, ctx)
    if len(places) > h['nth']:
        return [places[h['nth']]]
    for n in range(len(ctx) - 1, 0, -1):
        places = find(lines, ctx[-n:])
        if len(places) == 1:
            return places
    return []


def place(lines, h):
    """The index where the hook goes (its lines inserted there) and how many lines it replaces, or None."""
    if h.get('replaces'):
        n = len(h['replaces'])
        if h['after']:
            for p in candidates(lines, h):
                k = p + 1
                while k < len(lines) and not key(lines[k]):
                    k += 1
                if [key(l) for l in lines[k:k + n]] == h['replaces']:
                    return k, n
        # the replaced lines themselves, when they are at one place only
        spots = [k for k in range(len(lines)) if [key(l) for l in lines[k:k + n]] == h['replaces']]
        return (spots[0], n) if len(spots) == 1 else None
    if not h['after']:
        return 0, 0
    found = candidates(lines, h)
    if not found:
        return None
    at = found[0] + 1
    # PCSX2's blank lines after the landmark, as many as there were
    g = 0
    while g < h.get('gap', 0) and at < len(lines) and not key(lines[at]):
        at += 1
        g += 1
    return at, 0


def apply(root, hooks):
    missing = []
    by_file = {}
    for h in hooks:
        by_file.setdefault(h['file'], []).append(h)
    for path, hs in by_file.items():
        full = os.path.join(root, path)
        if not os.path.isfile(full):
            missing += [(h, 'the file is gone') for h in hs]
            continue
        text = open(full, encoding='utf-8').read()
        lines = text.splitlines()
        edits = []
        for h in hs:
            where = place(lines, h)
            if where is None:
                missing.append((h, 'its landmark not found'))
            else:
                edits.append((where[0], where[1], h['lines']))
        # bottom up, so the places found stay right; two hooks at one place in their order
        for at, n, new in sorted(edits, key=lambda e: e[0], reverse=True):
            lines[at:at + n] = new
        with open(full, 'w', encoding='utf-8') as f:
            f.write('\n'.join(lines) + ('\n' if text.endswith('\n') else ''))
    return missing


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('make', 'apply', 'check'):
        print(__doc__)
        sys.exit(2)
    if sys.argv[1] == 'make':
        make(sys.argv[2])
        return
    hooks = json.load(open(MANIFEST, encoding='utf-8'))
    if sys.argv[1] == 'apply':
        missing = apply(ROOT, hooks)
    else:
        import tempfile
        base = sys.argv[2]
        files = sorted(set(h['file'] for h in hooks))
        with tempfile.TemporaryDirectory() as tmp:
            for f in files:
                os.makedirs(os.path.join(tmp, os.path.dirname(f)), exist_ok=True)
                with open(os.path.join(tmp, f), 'w', encoding='utf-8') as out:
                    out.write(git('show', f'{base}:{f}'))
            missing = apply(tmp, hooks)
            apart = [f for f in files if open(os.path.join(tmp, f), encoding='utf-8').read()
                     != open(os.path.join(ROOT, f), encoding='utf-8').read()]
        if apart:
            print('hooks.json does not give this tree back from ' + base + ': ' + ', '.join(apart))
            sys.exit(1)
        extra = set(changed_files(base)) - set(files)
        if extra:
            print('PCSX2 files changed but not in hooks.json: ' + ', '.join(sorted(extra)))
            sys.exit(1)
    for h, why in missing:
        print(f"NOT PLACED {h['file']}: {why}; after {h['after'][-1:] or 'the start'}: {h['lines'][0].strip()}")
    if missing:
        sys.exit(1)
    print(f'{len(hooks)} hook(s) placed')


if __name__ == '__main__':
    main()
