"""Check the installed client signature without creating a connection."""
from inspect import signature
import pymodbus
from pymodbus.client import ModbusTcpClient

print("PyModbus", pymodbus.__version__)
for name, args in [
    ("write_register", dict(address=0, value=0)),
    ("read_holding_registers", dict(address=1, count=1)),
]:
    method = signature(getattr(ModbusTcpClient, name))
    print(name, method)
    for keyword in ("slave", "device_id"):
        try:
            method.bind(None, **args, **{keyword: 1})
        except TypeError as error:
            print(keyword, error)
        else:
            print(keyword, "인자 전달 가능")
