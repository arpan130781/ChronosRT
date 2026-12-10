package chronos.vis;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Zero-dependency flat JSON / array-of-string parser tailored cleanly for ChronosRT TCP frames.
 */
public final class JsonMini {
    private final String src;
    private int idx;

    private JsonMini(String src) {
        this.src = src;
        this.idx = 0;
    }

    public static Map<String, Object> parseObject(String json) {
        JsonMini p = new JsonMini(json);
        p.skipWs();
        return p.readObject();
    }

    public static String commandJson(String cmd) {
        return "{\"cmd\":\"" + escape(cmd) + "\"}";
    }

    public static String commandValueJson(String cmd, double value) {
        return "{\"cmd\":\"" + escape(cmd) + "\",\"value\":" + value + "}";
    }

    public static String commandFaultJson(String faultName) {
        return "{\"cmd\":\"inject_fault\",\"fault\":\"" + escape(faultName) + "\"}";
    }

    public static String escape(String s) {
        StringBuilder sb = new StringBuilder(s.length());
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            if (c == '\\' || c == '"') {
                sb.append('\\').append(c);
            } else if (c == '\n') {
                sb.append("\\n");
            } else {
                sb.append(c);
            }
        }
        return sb.toString();
    }

    private void skipWs() {
        while (idx < src.length() && Character.isWhitespace(src.charAt(idx))) {
            idx++;
        }
    }

    private char peek() {
        skipWs();
        if (idx >= src.length()) {
            throw new IllegalArgumentException("Unexpected end of JSON");
        }
        return src.charAt(idx);
    }

    private Map<String, Object> readObject() {
        Map<String, Object> out = new LinkedHashMap<>();
        if (peek() != '{') {
            throw new IllegalArgumentException("Expected '{'");
        }
        idx++;
        if (peek() == '}') {
            idx++;
            return out;
        }
        while (true) {
            String key = readString();
            if (peek() != ':') {
                throw new IllegalArgumentException("Expected ':'");
            }
            idx++;
            Object val = readValue();
            out.put(key, val);
            char sep = peek();
            if (sep == ',') {
                idx++;
            } else if (sep == '}') {
                idx++;
                break;
            } else {
                throw new IllegalArgumentException("Expected ',' or '}'");
            }
        }
        return out;
    }

    private Object readValue() {
        char c = peek();
        if (c == '"') {
            return readString();
        }
        if (c == '[') {
            return readArray();
        }
        if (c == '{') {
            return readObject();
        }
        if (c == 't' && src.startsWith("true", idx)) {
            idx += 4;
            return Boolean.TRUE;
        }
        if (c == 'f' && src.startsWith("false", idx)) {
            idx += 5;
            return Boolean.FALSE;
        }
        if (c == 'n' && src.startsWith("null", idx)) {
            idx += 4;
            return null;
        }
        return readNumber();
    }

    private List<Object> readArray() {
        List<Object> list = new ArrayList<>();
        idx++; // '['
        if (peek() == ']') {
            idx++;
            return list;
        }
        while (true) {
            list.add(readValue());
            char sep = peek();
            if (sep == ',') {
                idx++;
            } else if (sep == ']') {
                idx++;
                break;
            } else {
                throw new IllegalArgumentException("Expected ',' or ']'");
            }
        }
        return list;
    }

    private String readString() {
        if (peek() != '"') {
            throw new IllegalArgumentException("Expected '\"'");
        }
        idx++;
        StringBuilder sb = new StringBuilder();
        while (idx < src.length()) {
            char c = src.charAt(idx++);
            if (c == '"') {
                return sb.toString();
            }
            if (c == '\\' && idx < src.length()) {
                char esc = src.charAt(idx++);
                if (esc == 'n') {
                    sb.append('\n');
                } else if (esc == 't') {
                    sb.append('\t');
                } else {
                    sb.append(esc);
                }
            } else {
                sb.append(c);
            }
        }
        throw new IllegalArgumentException("Unterminated string");
    }

    private Number readNumber() {
        skipWs();
        int start = idx;
        while (idx < src.length()) {
            char c = src.charAt(idx);
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
                idx++;
            } else {
                break;
            }
        }
        return Double.valueOf(Double.parseDouble(src.substring(start, idx)));
    }
}
