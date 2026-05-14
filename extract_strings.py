import sys

def extract_strings(filename, min_length=4):
    with open(filename, 'rb') as f:
        data = f.read()
    
    strings = []
    current_string = ""
    for b in data:
        if 32 <= b <= 126:
            current_string += chr(b)
        else:
            if len(current_string) >= min_length:
                strings.append(current_string)
            current_string = ""
    return strings

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python extract_strings.py <filename>")
        sys.exit(1)
    
    all_strings = extract_strings(sys.argv[1])
    # Filter for interesting keywords
    keywords = ["Mic", "ES8311", "I2S", "Pin", "GPIO", "I2C", "Record", "Replay", "Visual", "Wave", "Freq"]
    for s in all_strings:
        if any(k.lower() in s.lower() for k in keywords):
            print(s)
