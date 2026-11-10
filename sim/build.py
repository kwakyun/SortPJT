# template.html 에 보드 A·B 코드를 넣어 SORT_Simulator.html 을 만든다
import pathlib, sys
root = pathlib.Path(__file__).resolve().parent.parent
t = (root/'sim/template.html').read_text(encoding='utf-8')
a = (root/'BoardA/SORT_BoardA/SORT_BoardA.ino').read_text(encoding='utf-8')
b = (root/'BoardB/SORT_BoardB/SORT_BoardB.ino').read_text(encoding='utf-8')
for src in (a, b):
    assert '</script' not in src.lower()
out = t.replace('__SRC_A__', '\n' + a).replace('__SRC_B__', '\n' + b)
(root/'sim/SORT_Simulator.html').write_text(out, encoding='utf-8')
print('built', len(out), 'bytes')
