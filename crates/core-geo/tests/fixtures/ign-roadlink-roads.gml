<?xml version='1.0' encoding='UTF-8'?>
<!-- Hand-written tn-ro:Road collection: a road that lists its links and carries the name, which is
     how a link inherits the street name. -->
<wfs:FeatureCollection xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
  xmlns:wfs="http://www.opengis.net/wfs/2.0"
  xmlns:gml="http://www.opengis.net/gml/3.2"
  xmlns:net="http://inspire.ec.europa.eu/schemas/net/4.0"
  xmlns:base="http://inspire.ec.europa.eu/schemas/base/3.3"
  xmlns:gn="http://inspire.ec.europa.eu/schemas/gn/4.0"
  xmlns:tn="http://inspire.ec.europa.eu/schemas/tn/4.0"
  xmlns:tn-ro="http://inspire.ec.europa.eu/schemas/tn-ro/4.0"
  xmlns:xlink="http://www.w3.org/1999/xlink"
  timeStamp="2026-01-01T00:00:00Z" numberMatched="1" numberReturned="1">
  <wfs:member>
    <tn-ro:Road gml:id="TN-RO_ROAD_VIAL_LI500000000001">
      <net:inspireId>
        <base:Identifier>
          <base:localId>VIAL_LI500000000001</base:localId>
          <base:namespace>TEST</base:namespace>
        </base:Identifier>
      </net:inspireId>
      <net:link xlink:href="https://example.invalid/wfs?ID=TN-RO_ROADLINK_VIAL_TR500000000001#TN-RO_ROADLINK_VIAL_TR500000000001"/>
      <net:link xlink:href="https://example.invalid/wfs?ID=TN-RO_ROADLINK_VIAL_TR500000000002#TN-RO_ROADLINK_VIAL_TR500000000002"/>
      <tn:geographicalName>
        <gn:GeographicalName>
          <gn:language xsi:nil="true" nilReason="other:unpopulated"/>
          <gn:nativeness xlink:href="http://inspire.ec.europa.eu/codelist/NativenessValue/endonym"/>
          <gn:spelling>
            <gn:SpellingOfName>
              <gn:text>CAMINO DEL ROBLE</gn:text>
              <gn:script>Latn</gn:script>
            </gn:SpellingOfName>
          </gn:spelling>
        </gn:GeographicalName>
      </tn:geographicalName>
      <tn-ro:nationalRoadCode>5000000001</tn-ro:nationalRoadCode>
    </tn-ro:Road>
  </wfs:member>
</wfs:FeatureCollection>
