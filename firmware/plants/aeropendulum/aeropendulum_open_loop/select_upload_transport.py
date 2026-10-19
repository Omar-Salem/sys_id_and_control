import os

Import("env")


transport = os.environ.get("AEROPENDULUM_UPLOAD_TRANSPORT", "usb")

if transport == "ota":
    env.Replace(
        UPLOAD_PROTOCOL="espota",
        UPLOAD_PORT="aeropendulum.local",
    )
elif transport == "usb":
    env.Replace(
        UPLOAD_PROTOCOL="esptool",
        UPLOAD_PORT="/dev/cu.usbserial-0001",
    )
else:
    raise ValueError(
        "AEROPENDULUM_UPLOAD_TRANSPORT must be either 'ota' or 'usb'.")
