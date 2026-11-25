from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm
import os 
import xml.etree.ElementTree as ET
import sys


def create_flyway_el(index, x, y):
    return ET.Element('xacro:create_flyway', {
        "index":f"{index}", 
        "x_cor":f"{x}", 
        "y_cor":f"{y}",
        "table_frame":f"${{table_frame}}"})
    

def create_flyway_els(xml_path):
    # The PMC writes the config with a trailing C-style NUL terminator,
    # which expat rejects as an invalid token. Strip NULs before parsing.
    with open(xml_path, 'rb') as f:
        data = f.read().replace(b'\x00', b'')
    root = ET.fromstring(data)
    layout_el = root.find('./flw/layout')
    
    if layout_el == None:
        print("Could not finde layout element")
        exit(1)
    
    row_el = layout_el.findall('./mapping/row/value')
    
    flyway_els = []
    
    for index, col_el in enumerate(layout_el.findall('./mapping/col/value')):
        col_num = col_el.text
        row_num = row_el[index].text
        flyway_els.append(create_flyway_el(index, col_num, row_num))
        
    return flyway_els 

def modify_urdf(urdf_path, flyway_els):
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    
    for child in root.findall('./xacro:macro/xacro:create_flyway', ns):
        root[0].remove(child)
    
    for el in flyway_els:
        ET.SubElement(root[0], el.tag, el.attrib)
    
    return tree
    


URDF_PATH = "src/flextrix_description/urdf/acopos_table.urdf.xacro"
INSTALL_URDF_PATH = "install/flextrix_description/share/flextrix_description/urdf/acopos_table.urdf.xacro"
PMC_CONFIG_PATH = "/home/ws/src/flextrix_description/config/pmc_config.xml"


#Get pmc ip env
is_connected = False
argv = sys.argv

print(f"Arguments: {argv}")

if (len(argv) > 1):
    pmc_ip = argv[1]
else:
    pmc_ip = os.getenv("PMC_IP_ADDRESS", "")
    
print(f"PMC_IP_ADDRESS: {pmc_ip}")

ns = {'xacro':'http://www.ros.org/wiki/xacro'}
ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro') 

if(pmc_ip == ""):
    print("PMC_IP_ADDRESS env not set, defaulting to localhost")
    is_connected = pmc.auto_search_and_connect_to_pmc()
else:
    is_connected = pmc.connect_to_specific_pmc(pmc_ip)
    
if(not is_connected):
    print("Could not connect to PMC, please check your connection and try again")
    exit(1)
    
save_config = pmc.save_pmc_config_xml_file(PMC_CONFIG_PATH)

# Strip the PMC's trailing NUL terminator so the file on disk is valid XML
# for every reader (planner, git diff, etc.).
with open(PMC_CONFIG_PATH, 'rb') as f:
    _cfg = f.read()
if b'\x00' in _cfg:
    with open(PMC_CONFIG_PATH, 'wb') as f:
        f.write(_cfg.replace(b'\x00', b''))

flyway_els = create_flyway_els(PMC_CONFIG_PATH)

urdf = modify_urdf(URDF_PATH, flyway_els)

urdf.write(INSTALL_URDF_PATH, xml_declaration=True, encoding=None)
urdf.write(URDF_PATH, xml_declaration=True, encoding=None)
