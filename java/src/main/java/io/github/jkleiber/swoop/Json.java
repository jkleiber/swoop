package io.github.jkleiber.swoop;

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
    StringBuilder out = new StringBuilder();
    write(out, this);
    return out.toString();
  }

  private static void write(StringBuilder out, Object value) {
    if (value instanceof Json json) {
      String separator = "{";
      for (Map.Entry<String, Object> field : json.fields.entrySet()) {
        out.append(separator);
        write(out, field.getKey());
        out.append(':');
        write(out, field.getValue());
        separator = ",";
      }
      out.append(json.fields.isEmpty() ? "{}" : "}");
    } else if (value instanceof double[] array) {
      out.append('[');
      for (int i = 0; i < array.length; i++) {
        out.append(i == 0 ? "" : ",");
        write(out, array[i]);
      }
      out.append(']');
    } else if (value instanceof List<?> list) {
      out.append('[');
      for (int i = 0; i < list.size(); i++) {
        out.append(i == 0 ? "" : ",");
        write(out, list.get(i));
      }
      out.append(']');
    } else if (value instanceof Double number) {
      if (!Double.isFinite(number)) {
        throw new IllegalArgumentException("configuration values must be finite, got " + number);
      }
      out.append(number);
    } else if (value instanceof Integer) {
      out.append(value);
    } else {
      out.append('"');
      for (char letter : value.toString().toCharArray()) {
        if (letter == '"' || letter == '\\') {
          out.append('\\').append(letter);
        } else if (letter < 0x20) {
          out.append(String.format("\\u%04x", (int) letter));
        } else {
          out.append(letter);
        }
      }
      out.append('"');
    }
  }
}
