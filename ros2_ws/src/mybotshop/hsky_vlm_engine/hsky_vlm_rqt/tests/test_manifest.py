from pathlib import Path
from xml.etree import ElementTree as ET

PKG = Path(__file__).resolve().parents[1]


def test_plugin_registration():
    package = ET.parse(PKG / 'package.xml').getroot()
    export = package.find('export')
    assert export.find('rqt_gui').attrib['plugin'] == '${prefix}/plugin.xml'
    plugin = ET.parse(PKG / 'plugin.xml').getroot()
    item = plugin.find('class')
    assert item.attrib['type'] == 'hsky_vlm_rqt.plugin.HskyVLMRqtPlugin'
    assert item.attrib['base_class_type'] == 'rqt_gui_py::Plugin'
    assert item.attrib['name'] == 'hsky_vlm_rqt/HskyVLMRqtPlugin'
