package io.github.jkleiber.trajopt;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Minimal JSON object writer, which keeps this package free of dependencies. */
final class Json {
  private final Map<String, Object> fields = new LinkedHashMap<>();

  Json put(String key, Object value) {
    fields.put(key, value);
    return this;
  }

  Json putAll(Json other) {
    fields.putAll(other.fields);
    return this;
  }

  @Override
  public String toString() {
    StringBuilder sb = new StringBuilder();
    write(sb, this);
    return sb.toString();
  }

  private static void write(StringBuilder sb, Object value) {
    if (value instanceof Json json) {
      String separator = "{";
      for (Map.Entry<String, Object> e : json.fields.entrySet()) {
        sb.append(separator);
        write(sb, e.getKey());
        sb.append(':');
        write(sb, e.getValue());
        separator = ",";
      }
      sb.append(json.fields.isEmpty() ? "{}" : "}");
    } else if (value instanceof double[] array) {
      sb.append('[');
      for (int i = 0; i < array.length; i++) {
        sb.append(i == 0 ? "" : ",");
        write(sb, array[i]);
      }
      sb.append(']');
    } else if (value instanceof List<?> list) {
      sb.append('[');
      for (int i = 0; i < list.size(); i++) {
        sb.append(i == 0 ? "" : ",");
        write(sb, list.get(i));
      }
      sb.append(']');
    } else if (value instanceof Double d) {
      if (!Double.isFinite(d)) {
        throw new IllegalArgumentException("configuration values must be finite, got " + d);
      }
      sb.append(d);
    } else if (value instanceof Integer) {
      sb.append(value);
    } else {
      sb.append('"');
      for (char c : value.toString().toCharArray()) {
        if (c == '"' || c == '\\') {
          sb.append('\\').append(c);
        } else if (c < 0x20) {
          sb.append(String.format("\\u%04x", (int) c));
        } else {
          sb.append(c);
        }
      }
      sb.append('"');
    }
  }
}
