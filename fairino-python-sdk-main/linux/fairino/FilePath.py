import os

def check_file():
    program_path = "/fruser/TEMV4.lua"   # The path used in LoadDefaultProgConfig
    if os.path.exists(program_path):
        print(f"Success: File found at {program_path}")
    else:
        print(f"Error: File NOT found at {program_path}")
        print("Listing contents of /fruser/ to debug:")
        try:
            for item in os.listdir("/fruser/"):
                print(f"  - {item}")
        except:
            print("Could not list /fruser/. Check permissions or SSH connection.")

if __name__ == "__main__":
    check_file()