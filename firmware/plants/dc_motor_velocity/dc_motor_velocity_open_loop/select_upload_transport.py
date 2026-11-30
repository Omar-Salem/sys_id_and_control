import os

Import("env")


transport = os.environ.get("DC_MOTOR_UPLOAD_TRANSPORT", "usb")

if transport == "ota":
    env.Replace(
        UPLOAD_PROTOCOL="espota",
        UPLOAD_PORT="dc-motor-velocity.local",
    )
elif transport == "usb":
    env.Replace(
        UPLOAD_PROTOCOL="esptool",
        UPLOAD_PORT="/dev/cu.usbserial-0001",
    )
else:
    raise ValueError(
        "DC_MOTOR_UPLOAD_TRANSPORT must be either 'ota' or 'usb'.")
