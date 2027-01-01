// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.RowScope
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.sizeIn
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.selection.toggleable
import androidx.compose.foundation.text.BasicTextField
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.drawBehind
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.SolidColor
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.heading
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

/*
 * The widgets: flat grey faces, 1 dp lines, rows of "label on the left, control on the right". Every tappable widget is at least 48 dp
 * high (Spacing.touch) and says what it is to TalkBack (role, state). Text sizes are in sp, so they follow the phone's text scale;
 * nothing here has a fixed height that would clip scaled text.
 */

@Composable
fun Label(text: String, modifier: Modifier = Modifier, color: Color = LocalPalette.current.muted, size: Int = TypeScale.SMALL) =
    Text(text, modifier, color = color, fontFamily = Sans, fontSize = size.sp)

/** A small title inside a page, marked as a heading for TalkBack. */
@Composable
fun SectionLabel(text: String, modifier: Modifier = Modifier) =
    Text(
        text, modifier.padding(top = 10.dp, bottom = 4.dp).semantics { heading() }, color = LocalPalette.current.text,
        fontFamily = Sans, fontSize = TypeScale.SMALL.sp, fontWeight = FontWeight.SemiBold,
    )

/** The bar over a group of rows, as wide as the screen. [trailing] sits at its right end. */
@Composable
fun HeaderBar(text: String, modifier: Modifier = Modifier, trailing: (@Composable RowScope.() -> Unit)? = null) {
    val p = LocalPalette.current
    Row(
        modifier.fillMaxWidth().heightIn(min = 30.dp).background(p.header).ruleBelow(p.border).padding(horizontal = 12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            text, Modifier.weight(1f).semantics { heading() }, color = p.text, fontFamily = Sans, fontSize = TypeScale.SMALL.sp,
            fontWeight = FontWeight.SemiBold, maxLines = 1, overflow = TextOverflow.Ellipsis,
        )
        trailing?.invoke(this)
    }
}

/** A 1 dp line along the bottom edge. */
fun Modifier.ruleBelow(color: Color): Modifier = drawBehind {
    val h = 1.dp.toPx()
    drawLine(color, Offset(0f, size.height - h / 2), Offset(size.width, size.height - h / 2), h)
}

/** A button: grey face, thin line; [on] is the chosen or running state. */
@Composable
fun PanelButton(text: String, on: Boolean = false, modifier: Modifier = Modifier, enabled: Boolean = true, onClick: () -> Unit) {
    val p = LocalPalette.current
    Box(
        modifier.heightIn(min = LocalSpacing.current.touch).clip(ControlShape).background(if (on) p.selected else p.button).border(1.dp, p.edge, ControlShape)
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick).padding(horizontal = 12.dp, vertical = 6.dp),
        contentAlignment = Alignment.Center,
    ) {
        Text(
            text, color = if (enabled) p.text else p.zero, fontFamily = Sans, fontSize = TypeScale.BODY.sp, maxLines = 2, overflow = TextOverflow.Ellipsis,
        )
    }
}

/** A square icon button with a content description for TalkBack. */
@Composable
fun OnAirIconButton(
    icon: ImageVector, description: String, modifier: Modifier = Modifier, tint: Color = LocalPalette.current.text,
    on: Boolean = false, enabled: Boolean = true, framed: Boolean = true, onClick: () -> Unit,
) {
    val p = LocalPalette.current
    val base = modifier.sizeIn(minWidth = LocalSpacing.current.touch, minHeight = LocalSpacing.current.touch).clip(ControlShape)
    Box(
        (if (framed) base.background(if (on) p.selected else p.button).border(1.dp, p.edge, ControlShape) else base)
            .clickable(enabled = enabled, role = Role.Button, onClick = onClick),
        contentAlignment = Alignment.Center,
    ) { Icon(icon, contentDescription = description, tint = if (enabled) tint else p.zero, modifier = Modifier.size(20.dp)) }
}

/** One of a row of small choices (a tab, a sort order, a service). Grey; the chosen one is filled. */
@Composable
fun Chip(
    text: String, modifier: Modifier = Modifier, color: Color = LocalPalette.current.text, selected: Boolean = false,
    minHeight: Boolean = true, onClick: (() -> Unit)? = null,
) {
    val p = LocalPalette.current
    var m = modifier
    if (minHeight && onClick != null) m = m.heightIn(min = LocalSpacing.current.touch)
    Box(m, contentAlignment = Alignment.Center) {
        Text(
            text,
            Modifier.clip(ControlShape).background(if (selected) p.selected else p.button).border(1.dp, p.edge, ControlShape)
                .then(if (onClick != null) Modifier.clickable(role = Role.Button, onClick = onClick) else Modifier)
                .padding(horizontal = 10.dp, vertical = 6.dp),
            color = color, fontFamily = Sans, fontSize = TypeScale.SMALL.sp, maxLines = 1,
        )
    }
}

/** An on/off row: the words (and an optional line of help) on the left, the box on the right; the whole row is the touch target. */
@Composable
fun CheckRow(text: String, checked: Boolean, onChange: (Boolean) -> Unit, help: String? = null, enabled: Boolean = true) {
    val p = LocalPalette.current
    Row(
        Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).ruleBelow(p.rule)
            .toggleable(checked, enabled = enabled, role = Role.Checkbox, onValueChange = onChange).padding(vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(Modifier.weight(1f).padding(end = 12.dp)) {
            Text(text, color = if (enabled) p.text else p.zero, fontFamily = Sans, fontSize = TypeScale.BODY.sp)
            if (help != null) Text(help, color = p.muted, fontFamily = Sans, fontSize = TypeScale.CAPTION.sp)
        }
        Box(
            Modifier.size(22.dp).clip(ControlShape).background(if (checked && enabled) p.accent else p.field).border(1.dp, if (checked && enabled) p.accent else p.edge, ControlShape),
            contentAlignment = Alignment.Center,
        ) { if (checked) Icon(OnAirIcons.Check, contentDescription = null, tint = p.plate, modifier = Modifier.size(18.dp)) }
    }
}

/** A row that opens something: the words, and the state or a chevron on the right. */
@Composable
fun LinkRow(title: String, value: String = "", onClick: () -> Unit) {
    val p = LocalPalette.current
    Row(
        Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).ruleBelow(p.rule).clickable(role = Role.Button, onClick = onClick).padding(vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(title, Modifier.weight(1f), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp)
        if (value.isNotEmpty()) Text(value, Modifier.padding(end = 6.dp), color = p.muted, fontFamily = Sans, fontSize = TypeScale.SMALL.sp)
        Icon(OnAirIcons.ChevronRight, contentDescription = null, tint = p.muted, modifier = Modifier.size(18.dp))
    }
}

/** A row that only tells something. */
@Composable
fun ValueRow(label: String, value: String, color: Color = LocalPalette.current.text) {
    val p = LocalPalette.current
    Row(
        Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).ruleBelow(p.rule).semantics(mergeDescendants = true) {}.padding(vertical = 6.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(label, Modifier.weight(1f), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp)
        Text(value, color = color, fontFamily = Mono, fontSize = TypeScale.SMALL.sp)
    }
}

/** A decoded fact: a name column, then the value. Dense, as the data panels on the desktop. */
@Composable
fun KeyValue(key: String, value: String, modifier: Modifier = Modifier, color: Color = LocalPalette.current.text) {
    val p = LocalPalette.current
    Row(modifier.fillMaxWidth().semantics(mergeDescendants = true) {}.padding(vertical = 2.dp)) {
        Text(key, Modifier.width(120.dp).padding(end = 8.dp), color = p.muted, fontFamily = Sans, fontSize = TypeScale.SMALL.sp)
        Text(value, Modifier.weight(1f), color = color, fontFamily = Mono, fontSize = TypeScale.SMALL.sp)
    }
}

@Composable
fun TextBox(
    value: String, onValue: (String) -> Unit, modifier: Modifier = Modifier, numeric: Boolean = false, label: String? = null,
    placeholder: String? = null, onDone: (() -> Unit)? = null, secret: Boolean = false,
) {
    val p = LocalPalette.current
    Column(modifier.padding(vertical = 4.dp)) {
        if (label != null) Label(label, Modifier.padding(bottom = 2.dp))
        Box(Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).clip(ControlShape).background(p.field).border(1.dp, p.edge, ControlShape).padding(horizontal = 10.dp), contentAlignment = Alignment.CenterStart) {
            PlainField(value, onValue, label ?: placeholder ?: "", placeholder, numeric, onDone, secret)
        }
    }
}

/** The text field itself, without a frame. */
@Composable
fun PlainField(value: String, onValue: (String) -> Unit, description: String, placeholder: String? = null, numeric: Boolean = false, onDone: (() -> Unit)? = null, secret: Boolean = false) {
    val p = LocalPalette.current
    if (value.isEmpty() && placeholder != null) Text(placeholder, color = p.muted, fontFamily = Mono, fontSize = TypeScale.BODY.sp, maxLines = 1, overflow = TextOverflow.Ellipsis)
    BasicTextField(
        value, onValue, singleLine = true,
        textStyle = TextStyle(color = p.text, fontFamily = Mono, fontSize = TypeScale.BODY.sp),
        cursorBrush = SolidColor(p.accent),
        visualTransformation = if (secret) PasswordVisualTransformation() else VisualTransformation.None,
        keyboardOptions = KeyboardOptions(keyboardType = if (secret) KeyboardType.Password else if (numeric) KeyboardType.Decimal else KeyboardType.Text, imeAction = if (onDone != null) ImeAction.Done else ImeAction.Default),
        keyboardActions = KeyboardActions(onDone = { onDone?.invoke() }),
        modifier = Modifier.fillMaxWidth().semantics { if (description.isNotEmpty()) contentDescription = description },
    )
}

/** A closed drop-down: shows the chosen entry, opens a list. With a [label] it is a row, the list on the right. */
@Composable
fun Dropdown(items: List<String>, selected: Int, onSelect: (Int) -> Unit, modifier: Modifier = Modifier, label: String? = null) {
    val p = LocalPalette.current
    if (label == null) { DropdownFace(items, selected, onSelect, modifier, null); return }
    Row(modifier.fillMaxWidth().heightIn(min = 52.dp).ruleBelow(p.rule).padding(vertical = 2.dp), verticalAlignment = Alignment.CenterVertically) {
        Text(label, Modifier.weight(1f).padding(end = 12.dp), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp)
        DropdownFace(items, selected, onSelect, Modifier.width(186.dp), label)
    }
}

@Composable
private fun DropdownFace(items: List<String>, selected: Int, onSelect: (Int) -> Unit, modifier: Modifier, label: String?) {
    val p = LocalPalette.current
    var open by remember { mutableStateOf(false) }
    val current = items.getOrElse(selected) { "" }
    Box(modifier) {
        Row(
            Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).clip(ControlShape).background(p.field).border(1.dp, p.edge, ControlShape)
                .clickable(role = Role.DropdownList) { open = true }
                .semantics { if (label != null) contentDescription = label; stateDescription = current }
                .padding(horizontal = 10.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(current, Modifier.weight(1f), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp, maxLines = 1, overflow = TextOverflow.Ellipsis)
            Icon(OnAirIcons.ChevronDown, contentDescription = null, tint = p.muted, modifier = Modifier.size(16.dp))
        }
        DropdownMenu(open, { open = false }) {
            items.forEachIndexed { i, t ->
                DropdownMenuItem(
                    text = { Text(t, fontFamily = Mono, fontSize = TypeScale.SMALL.sp, color = p.text) },
                    modifier = if (i == selected) Modifier.background(p.selected) else Modifier,
                    onClick = { open = false; onSelect(i) },
                )
            }
        }
    }
}

/** A slider: a 4 dp track and a small square grip. */
@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun FlatSlider(
    value: Float, onChange: (Float) -> Unit, description: String, valueText: String, modifier: Modifier = Modifier,
    range: ClosedFloatingPointRange<Float> = 0f..1f, enabled: Boolean = true, onDone: () -> Unit = {},
) {
    val p = LocalPalette.current
    val span = (range.endInclusive - range.start).coerceAtLeast(1e-6f)
    Slider(
        value = value, onValueChange = onChange, modifier = modifier.semantics { contentDescription = description; stateDescription = valueText },
        enabled = enabled, onValueChangeFinished = onDone, valueRange = range,
        thumb = { Box(Modifier.width(10.dp).height(22.dp).clip(ControlShape).background(if (enabled) p.text else p.zero)) },
        track = { s ->
            Box(Modifier.fillMaxWidth().height(4.dp).background(p.edge)) {
                Box(Modifier.fillMaxHeight().fillMaxWidth(((s.value - range.start) / span).coerceIn(0f, 1f)).background(if (enabled) p.accent else p.zero))
            }
        },
    )
}

/** A labelled slider. [onChange] moves a local value while dragging; [onDone] commits it when the finger lifts. */
@Composable
fun SliderRow(label: String, value: Float, range: ClosedFloatingPointRange<Float>, valueText: String, onChange: (Float) -> Unit, onDone: () -> Unit = {}, enabled: Boolean = true) {
    val p = LocalPalette.current
    Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).ruleBelow(p.rule)) {
        Text(label, Modifier.widthIn(min = 84.dp, max = 120.dp).padding(end = 8.dp), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp)
        FlatSlider(value, onChange, label, valueText, Modifier.weight(1f), range, enabled, onDone)
        Text(valueText, Modifier.widthIn(min = 62.dp).padding(start = 8.dp), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp, textAlign = androidx.compose.ui.text.style.TextAlign.End)
    }
}

/** The rows under a [HeaderBar]. */
@Composable
fun Section(modifier: Modifier = Modifier, content: @Composable () -> Unit) = Column(modifier.fillMaxWidth().padding(horizontal = 12.dp)) { content() }

/** A row of [content] 8 dp apart. */
@Composable
fun ToolRow(modifier: Modifier = Modifier, content: @Composable RowScope.() -> Unit) =
    Row(modifier.padding(vertical = 4.dp), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically, content = content)
