#!/usr/bin/env python3
"""xacro展開後のURDFを1行に圧縮して標準出力へ流すヘルパー。

gazebo_ros2_control プラグインは robot_description を
`--param robot_description:=<xml>` というROSパラメータ上書きルールの
文字列として内部的に組み立てて再パースする。この文字列に改行が含まれると
rcl の引数パーサ(rcl/arguments.c)がルールとして解釈できずに
`parser error Couldn't parse parameter override rule` で失敗する
(このプロジェクトで実際に遭遇したエラー。docs/gazebo_challenge.md参照)。

XMLコメントも含めて改行・余分な空白を除去することで、
1行のXML文字列としてロードできるようにする。
"""
import sys
import xml.etree.ElementTree as ET


class _CommentStrippingParser(ET.XMLParser):
    def comment(self, text):
        pass  # コメントは読み飛ばす(ElementTreeはデフォルトで<!--...-->を保持しないため実質不要だが明示)


def main():
    data = sys.stdin.read()
    root = ET.fromstring(data)
    # インデント用の空白テキストノードを全て潰して1行化する
    for elem in root.iter():
        if elem.text and elem.text.isspace():
            elem.text = None
        if elem.tail and elem.tail.isspace():
            elem.tail = None
    xml_bytes = ET.tostring(root, encoding='unicode')
    sys.stdout.write(xml_bytes)


if __name__ == '__main__':
    main()
